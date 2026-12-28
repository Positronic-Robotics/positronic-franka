"""Franka Desk web API client for headless brake, FCI, and self-test control.

libfranka (the ``_franka`` bindings) cannot open brakes, activate the FCI, or run the periodic TD2 safety
self-test; those live only behind Desk's HTTPS/JSON API on the robot's web port. ``Desk`` speaks that API. Used
as a context manager it takes robot control on entry and always releases it on exit, so a crashed or failing
session never strands control:

    with Desk(host, login, password) as desk:
        desk.prepare()  # self-test if due, open brakes, activate FCI
        ...             # run the arm over libfranka
"""

import base64
import contextlib
import hashlib
import logging
import time

import requests
import urllib3

logger = logging.getLogger(__name__)

# The TD2 safety self-test must run every 24h; run it proactively when the next one is due within this window
# so a session never stalls waiting for a mandatory test mid-run.
SELF_TEST_LEAD_SEC = 3600

# Unlocking/locking physically releases or engages the 7 joint brakes; Desk holds the POST open for the whole
# operation, which runs far longer than a normal request.
_BRAKE_OP_TIMEOUT_SEC = 60.0
_BRAKE_TIMEOUT_SEC = 20.0
_FCI_TIMEOUT_SEC = 15.0
_SELF_TEST_TIMEOUT_SEC = 180.0
_POLL_INTERVAL_SEC = 0.5

# After the reboot POST the box answers briefly, then drops off the network for ~40s before it returns.
_REBOOT_DOWN_TIMEOUT_SEC = 30.0
_REBOOT_UP_TIMEOUT_SEC = 180.0
_REBOOT_POLL_INTERVAL_SEC = 2.0
# Consecutive settled reads required before the rebooted controller is treated as ready.
_REBOOT_READY_STABLE_READS = 3

# An active recoverable safety error puts the safety controller into Recovery, where Desk refuses every action
# (424 ActionUnavailable/RecoverableErrorActive) — including unlocking the brakes and running the self-test — until
# the error is acknowledged. Maps the flags Desk reports to the error ids its acknowledge endpoint expects.
_ACKNOWLEDGEABLE_ERRORS = {
    'td2Timeout': 'TD2Timeout',
    'genericJointError': 'GenericJointError',
    'jointPositionError': 'JointPosition',
}


# The operating mode in which Desk refuses FCI (424 ActionUnavailable/WrongOperatingMode). A hand recovery of a joint
# in Desk can leave it.
PROGRAMMING_MODE = 'Programming'


def _acknowledgeable_errors(status: dict) -> list[str]:
    return [error_id for flag, error_id in _ACKNOWLEDGEABLE_ERRORS.items() if status['recoverableErrors'][flag]]


def _safety_error_reasons(status: dict) -> list[str]:
    reasons = status['safetyControllerStatusReason']
    return [reason for reason, active in reasons.items() if (any(active) if isinstance(active, list) else active)]


def encode_password(login: str, password: str) -> str:
    """Encode a Desk password the way the Desk web client does: base64 of the comma-joined sha256 digest bytes."""
    digest = hashlib.sha256(f'{password}#{login}@franka'.encode()).digest()
    return base64.b64encode(','.join(str(b) for b in digest).encode()).decode()


class SafetyControllerError(RuntimeError):
    """The safety controller is in an unrecoverable ``SafetyError`` state; Desk refuses every recovery action until
    the control box is rebooted (``Desk.reboot()`` or the Desk web UI)."""

    def __init__(self, reasons: list[str]):
        self.reasons = tuple(reasons)
        detail = ', '.join(reasons) if reasons else 'no reason reported'
        super().__init__(
            f'Safety controller is in SafetyError ({detail}); Desk refuses every recovery action in this state. '
            f'Reboot the control box (`Desk.reboot()` or the Desk web UI).'
        )


class ProgrammingModeError(RuntimeError):
    """Desk is in Programming mode and refuses FCI. A control box reboot (``Desk.reboot()``) clears the mode."""

    def __str__(self) -> str:
        return (
            f'Desk is in {PROGRAMMING_MODE} mode, so it refuses FCI. Reboot the control box (`Desk.reboot()` or the '
            'Desk web UI).'
        )


class JointRecoveryRequired(RuntimeError):
    """Desk demands a recovery that a person does at the robot with the X4 enabling device.

    Desk refuses to open the brakes until the recovery is done, and an acknowledge or a self-test does not clear it.
    ``joints`` maps each demanded recovery to its joints, numbered from 1.
    """

    def __init__(self, joints: dict[str, tuple[int, ...]]):
        # The one argument is the whole state, so the error pickles across a process boundary.
        super().__init__(joints)
        self.joints = joints

    @staticmethod
    def _joint_names(numbers: tuple[int, ...]) -> str:
        return f'joint {numbers[0]}' if len(numbers) == 1 else f'joints {", ".join(map(str, numbers))}'

    def __str__(self) -> str:
        demands = '; '.join(
            f'{self._joint_names(numbers)} ({recovery})' if numbers else recovery
            for recovery, numbers in self.joints.items()
        )
        return (
            f'Desk demands a recovery at the robot: {demands}. Desk does not open the brakes until a person does it, '
            'and a self-test does not clear it. In Desk, start the recovery for the joint, then hold the X4 enabling '
            'device at the arm base while Desk moves the joint to its reference mark.'
        )


class ControlHeldElsewhere(RuntimeError):
    """Another Desk login holds robot control, so this session cannot take it. ``holder`` is that login, or None
    where Desk names no holder."""

    def __init__(self, host: str, holder: str | None):
        # The arguments are the whole state, so the error pickles across a process boundary.
        super().__init__(host, holder)
        self.host = host
        self.holder = holder

    def __str__(self) -> str:
        holder = f': Desk login {self.holder!r}' if self.holder else ''
        return (
            f'Another session holds robot control{holder}. Open Franka Desk at https://{self.host}, release control '
            'there, then try again.'
        )


class Desk:
    def __init__(self, host: str, login: str, password: str, timeout: float = 10.0):
        self.host = host
        self._login = login
        self._password = password
        self._timeout = timeout
        self._session = requests.Session()
        self._session.verify = False
        self._control_token: str | None = None
        self._control_id: int | None = None
        self._rebooted = False
        urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)

    def _request(self, method: str, path: str, **kwargs) -> requests.Response:
        headers = kwargs.pop('headers', {})
        timeout = kwargs.pop('timeout', self._timeout)
        if self._control_token is not None:
            headers['X-Control-Token'] = self._control_token
        response = self._session.request(
            method, f'https://{self.host}{path}', headers=headers, timeout=timeout, **kwargs
        )
        self._raise_for_status(response, method, path)
        return response

    @staticmethod
    def _raise_for_status(response: requests.Response, method: str, path: str) -> None:
        """Raise the `HTTPError` of a refused request, and log the body Desk answered with."""
        if not response.ok:
            # The status names no cause. Desk states it in the body, for example the error that blocks a 424.
            logger.error('Desk answered %s %s with %d: %s', method, path, response.status_code, response.text)
        response.raise_for_status()

    def _authenticate(self) -> None:
        encoded = encode_password(self._login, self._password)
        path = '/admin/api/login'
        response = self._session.post(
            f'https://{self.host}{path}', json={'login': self._login, 'password': encoded}, timeout=self._timeout
        )
        self._raise_for_status(response, 'POST', path)
        self._session.cookies.set('authorization', response.text.strip())

    def _take_control(self) -> None:
        # A request made while control is held becomes a pending token that Desk promotes to active once the holder
        # releases, silently transferring control here. Refuse up front if control is held; and if control is taken
        # in the race between that check and our request, drop the pending token rather than keep it.
        if (active := self._token_state()['activeToken']) is not None:
            raise ControlHeldElsewhere(self.host, active['ownedBy'])
        request = self._request('POST', '/admin/api/control-token/request', json={'requestedBy': self._login}).json()
        self._control_token, self._control_id = request['token'], request['id']
        try:
            active = self._token_state()['activeToken']
        except Exception:
            # The POST most likely granted us the token; release it rather than strand it, then surface the
            # original error.
            with contextlib.suppress(Exception):
                self._release_control()
            raise
        if active is None or active['id'] != request['id']:
            self._control_token = self._control_id = None
            self._request(
                'DELETE',
                f'/admin/api/control-token/request/{request["id"]}',
                json={'token': request['token']},
                headers={'X-Control-Token': request['token']},
            )
            raise ControlHeldElsewhere(self.host, None if active is None else active['ownedBy'])

    def ensure_control(self) -> None:
        """Take robot control again where Desk no longer knows this session's token, as after another login held it.

        Raises `ControlHeldElsewhere` while another login holds control. It never forces control.
        """
        active = self._token_state()['activeToken']
        if active is not None and active['id'] == self._control_id:
            return
        logger.warning("Desk no longer knows this session's control token; taking control again")
        # Desk does not revive a token it dropped, and a request that carries one can answer 404 ControlTokenUnknown.
        self._control_token = self._control_id = None
        self._take_control()

    def _release_control(self) -> None:
        if self._control_token is None:
            return
        self._request('DELETE', '/admin/api/control-token', json={'token': self._control_token})
        self._control_token = self._control_id = None

    def _token_state(self) -> dict:
        return self._request('GET', '/admin/api/control-token').json()

    def safety_status(self) -> dict:
        return self._request('GET', '/admin/api/safety/status').json()

    def operating_mode(self) -> str:
        """The operating mode as Desk names it, for example ``Execution`` or ``Programming``."""
        return self._request('GET', '/api/system/operating-mode').json()['status']

    def _wait_for_brakes(self, state: str) -> None:
        deadline = time.monotonic() + _BRAKE_TIMEOUT_SEC
        while time.monotonic() < deadline:
            if all(brake == state for brake in self.safety_status()['brakeState']):
                return
            time.sleep(_POLL_INTERVAL_SEC)
        raise TimeoutError(f'Brakes did not reach {state!r} within {_BRAKE_TIMEOUT_SEC}s')

    def open_brakes(self) -> None:
        started = time.monotonic()
        self._request('POST', '/desk/api/joints/unlock', timeout=_BRAKE_OP_TIMEOUT_SEC)
        posted = time.monotonic()
        self._wait_for_brakes('Unlocked')
        logger.info(
            'Desk unlocked the brakes: POST %.1f s, brake state %.1f s', posted - started, time.monotonic() - posted
        )

    def close_brakes(self) -> None:
        self._request('POST', '/desk/api/joints/lock', timeout=_BRAKE_OP_TIMEOUT_SEC)
        self._wait_for_brakes('Locked')

    def activate_fci(self) -> None:
        # Desk acknowledges the POST before FCI mode is actually up; connecting libfranka in that window is
        # refused, so wait until Desk reports FCI active.
        encoded = base64.b64encode(self._control_token.encode()).decode()
        self._request('POST', '/desk/api/system/fci', data={'token': encoded})
        deadline = time.monotonic() + _FCI_TIMEOUT_SEC
        while time.monotonic() < deadline:
            if self._token_state()['fciActive']:
                return
            time.sleep(_POLL_INTERVAL_SEC)
        raise TimeoutError(f'FCI did not activate within {_FCI_TIMEOUT_SEC}s')

    def deactivate_fci(self) -> None:
        self._request('DELETE', '/admin/api/control-token/fci', json={'token': self._control_token})

    def reboot(self, wait: bool = False) -> None:
        """Reboot the control box. Authenticates on its own and needs no robot control, so it is usable outside the
        context manager — the recovery path when a stranded control token makes `__enter__` refuse. The reboot resets
        FCI, brakes, and the control token, so context teardown becomes a no-op — but only once the reboot is
        confirmed to have taken effect (with `wait`, once the box is observed to go offline), so a POST that never
        rebooted still tears the session down cleanly. The box is unreachable for ~40s afterwards; with `wait`, block
        until it has gone down and its safety controller has settled, raising `TimeoutError` if it never goes down or
        never settles. The box can go down before it answers the POST: with `wait` the reboot goes on, and without it
        the lost connection raises `ConnectionError`."""
        self._authenticate()
        try:
            self._request('POST', '/admin/api/reboot')
        except requests.exceptions.ConnectionError as exc:
            # No answer does not say whether the box took the reboot. Only its downtime does.
            if not wait:
                raise
            logger.warning('The reboot POST got no answer (%s); waiting for the control box to go down', exc)
        if wait:
            self._await_downtime()
        self._control_token = self._control_id = None
        self._rebooted = True
        if wait:
            self._await_settle()

    def _reachable(self) -> bool:
        # Any HTTP response means the box is up; only a connection or timeout failure is real downtime. An HTTP
        # error status must not count as down, or a transient 5xx from a box that never rebooted would be mistaken
        # for the reboot taking effect.
        try:
            self._session.get(f'https://{self.host}/admin/api/safety/status', timeout=self._timeout)
            return True
        except (requests.exceptions.ConnectionError, requests.exceptions.Timeout):
            return False

    def _await_downtime(self) -> None:
        # The reboot POST returns before the box goes offline. Require observing it drop off the network — a reboot
        # that silently did not happen would otherwise look like an instant recovery and strand the live session.
        deadline = time.monotonic() + _REBOOT_DOWN_TIMEOUT_SEC
        while self._reachable():
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f'Control box stayed reachable {_REBOOT_DOWN_TIMEOUT_SEC:.0f}s after the reboot; it did not go down'
                )
            time.sleep(_REBOOT_POLL_INTERVAL_SEC)

    def _controller_settled(self) -> bool:
        # The web API answers before the controller finishes arming; a brake-unlock while it is still arming is
        # refused (424). Return only once it has settled into a state `prepare()` acts on to completion: `Work`,
        # an acknowledgeable `Recovery` (a reboot skips the overdue TD2 test, so the box can return in `Recovery`
        # with `td2Timeout`), or a `SafetyError` a reboot did not clear — which `prepare()` re-raises promptly
        # rather than leaving the wait to time out on an already-terminal fault.
        try:
            status = self.safety_status()
        except requests.exceptions.RequestException:
            return False
        return status['safetyControllerStatus'] in ('Work', 'SafetyError') or bool(_acknowledgeable_errors(status))

    def _await_settle(self) -> None:
        # The web API answers before the controller finishes arming; wait until it settles into a state prepare()
        # can act on, confirmed across a few reads, before returning.
        deadline = time.monotonic() + _REBOOT_UP_TIMEOUT_SEC
        stable = 0
        while time.monotonic() < deadline:
            stable = stable + 1 if self._controller_settled() else 0
            if stable >= _REBOOT_READY_STABLE_READS:
                return
            time.sleep(_REBOOT_POLL_INTERVAL_SEC)
        raise TimeoutError(f'Control box did not settle within {_REBOOT_UP_TIMEOUT_SEC:.0f}s of the reboot')

    @staticmethod
    def _refuse_demanded_recoveries(status: dict) -> None:
        """Raise `JointRecoveryRequired` naming each joint, from 1 as Desk's recovery screen shows it."""
        demanded = {}
        for recovery, joints in status['demandedRecoveries'].items():
            if isinstance(joints, list):
                if any(joints):
                    demanded[recovery] = tuple(index + 1 for index, flagged in enumerate(joints) if flagged)
            elif joints:
                demanded[recovery] = ()
        if demanded:
            raise JointRecoveryRequired(demanded)

    def run_self_test(self) -> None:
        """Acknowledge any recoverable safety error, run the TD2 self-test, and return when the test has ended.
        Mirrors Desk's "Acknowledge & Execute": once the tests are overdue the error must be acknowledged before Desk
        allows anything else. Raises `JointRecoveryRequired` before either step while Desk demands a recovery."""
        status = self.safety_status()
        self._refuse_demanded_recoveries(status)
        for error_id in _acknowledgeable_errors(status):
            logger.info('Acknowledging recoverable safety error %s', error_id)
            self._request('POST', f'/admin/api/safety/recoverable-safety-errors/acknowledge?error_id={error_id}')
        # The countdown falls, and only the restart at the end of the test raises it. The restart value is not known,
        # so a rise between two reads marks the end.
        last_time_to_td2 = self.safety_status()['timeToTd2']
        self._request('POST', '/admin/api/safety/td2-tests/execute')
        deadline = time.monotonic() + _SELF_TEST_TIMEOUT_SEC
        while time.monotonic() < deadline:
            time_to_td2 = self.safety_status()['timeToTd2']
            if time_to_td2 > last_time_to_td2:
                return
            last_time_to_td2 = time_to_td2
            time.sleep(_POLL_INTERVAL_SEC)
        raise TimeoutError(f'TD2 self-test did not complete within {_SELF_TEST_TIMEOUT_SEC}s')

    def prepare(self) -> None:
        """Run the TD2 self-test if one is due or overdue, open the brakes, and activate FCI. Requires held control.

        Raises `JointRecoveryRequired` while Desk demands a recovery: before any acknowledge or self-test, and when
        the self-test leaves one. Raises `ProgrammingModeError` in Programming mode, after the check for a demanded
        recovery and before any other step.
        """
        status = self.safety_status()
        if status['safetyControllerStatus'] == 'SafetyError':
            raise SafetyControllerError(_safety_error_reasons(status))
        self._refuse_demanded_recoveries(status)
        if self.operating_mode() == PROGRAMMING_MODE:
            raise ProgrammingModeError()
        if status['timeToTd2'] <= SELF_TEST_LEAD_SEC or _acknowledgeable_errors(status):
            logger.info('TD2 self-test due within %ds, running it now', SELF_TEST_LEAD_SEC)
            self.run_self_test()
        try:
            self.open_brakes()
        except requests.HTTPError as refused:
            # The self-test can itself leave a joint that demands a recovery; Desk then refuses the unlock with 424.
            if refused.response is not None and refused.response.status_code == requests.codes.failed_dependency:
                self._refuse_demanded_recoveries(self.safety_status())
            raise
        self.activate_fci()

    def __enter__(self) -> 'Desk':
        self._rebooted = False
        self._authenticate()
        self._take_control()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        # A reboot already reset FCI, brakes, and the control token and left the box unreachable, so teardown is
        # moot and its status calls would only raise connection errors.
        if self._rebooted:
            return
        # A session that `ensure_control()` refused holds no token: FCI and the brakes are the holder's.
        if self._control_token is None:
            return
        # Each teardown step is attempted even if the previous one fails: leaving the brakes open or the control
        # token held is worse than any single failed request.
        try:
            try:
                if self._token_state()['fciActive']:
                    self.deactivate_fci()
            finally:
                if any(brake == 'Unlocked' for brake in self.safety_status()['brakeState']):
                    self.close_brakes()
        finally:
            self._release_control()
