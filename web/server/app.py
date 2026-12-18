"""braco: the team's web interface to the myCobot 280.

Live telemetry and control of the arm, pick and place through braco_mission, its camera, the
ROS 2 graph, docs and sprints,
shared in real time by everybody who has the page open (see session.py).

    ARM_MOCK=1 uvicorn web.server.app:app --port 8000      # PC, no arm
    ARM_SOURCE=ros uvicorn web.server.app:app --host 0.0.0.0 --port 8000
                                                           # Jetson, inside the real container

Run ONE process (no --workers > 1): presence, the control lease and the
activity log live in memory.

The page is a plain ROS 2 client of arm_driver: it never opens the serial port.
With ARM_SOURCE=ros the control lease is also arm_driver's control owner "web"
(docs/decisions/ADR-0002-unique-control.md): taking it fails with 409 while the
joystick or zero/park has the arm.

Environment (one of ARM_MOCK / ARM_SOURCE is required):
    ARM_MOCK=1         synthetic data instead of the arm
    ARM_SOURCE=ros     the arm through arm_driver (ROS 2); what the real container uses
    ARM_SOURCE=gazebo  arm simulated in Gazebo over ROS 2 (PC only: the sim container
                       of make up)
    BRACO_ROS=0        do not start ROS 2 at all (health and graph stay empty)
    GZ_JOINT_NAMES     joint names in /joint_states, comma separated
    GITHUB_TOKEN       optional, raises the GitHub API rate limit
"""

import asyncio
import json
import os
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import PlainTextResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import docs, github, model, ros
from .arm import (
    JOINT_LIMITS,
    POSES,
    GazeboArm,
    MockArm,
    RefusedError,
    RestingError,
    RosArm,
    StoppedError,
    check_awake,
    check_locked,
    check_not_stopped,
)
from .camera import BOUNDARY, Camera
from .mission import APPROACH_DEFAULT_M, MissionBusyError, MockPickPlace, PickPlace
from .role import machine_role
from .ros_graph import Graph
from .ros_health import Health
from .session import BusyError, ControlError, Hub, LockedError, drain, new_queue

STATIC = Path(__file__).resolve().parents[1] / 'static'
PUSH_PERIOD = 0.2  # telemetry
HEALTH_EVERY = 5  # x PUSH_PERIOD: health, lease tick
GRAPH_EVERY = 10  # x PUSH_PERIOD: graph, to the clients on the ROS page
ECHO_EVERY = 3  # x PUSH_PERIOD: watched topics
ROS_ENABLED = os.environ.get('BRACO_ROS', '1') != '0'


def build_arm():
    if os.environ.get('ARM_MOCK') == '1':
        return MockArm()
    source = os.environ.get('ARM_SOURCE', '')
    if source == 'ros':
        return RosArm()
    if source == 'gazebo':
        role = machine_role()
        if role != 'pc':
            raise RuntimeError(
                'ARM_SOURCE=gazebo only runs on the PC (this machine is the {})'.format(role)
            )
        names = os.environ.get('GZ_JOINT_NAMES')
        return GazeboArm([n.strip() for n in names.split(',')] if names else None)
    if source:
        raise RuntimeError('unknown ARM_SOURCE={!r}: use ros or gazebo'.format(source))
    # The serial port belongs to arm_driver: the page never opens it itself
    raise RuntimeError('no arm source: set ARM_SOURCE=ros (real container) or ARM_MOCK=1')


arm = build_arm()
hub = Hub(control=arm)
arm.on_control_lost = hub.control_lost  # RosArm: the joystick forced the control away
mission = MockPickPlace() if isinstance(arm, MockArm) else PickPlace(ros.bridge)
MISSION_BORROWER = 'mission'  # braco_mission's control owner name in arm_driver
health = Health(ros.bridge)
graph = Graph(ros.bridge)
camera = Camera(ros.bridge)
_latest = {}  # last health sent, for new connections and change detection


def _mission_changed(state):
    hub.broadcast({'type': 'mission', 'data': state})


def _mission_done(result, by, by_id):
    """A pick-and-place goal ended: the operator gets the control back, everybody is told."""
    hub.give_back()
    if result['success']:
        action = 'pick and place done'
    elif result.get('cancelled'):
        action = 'pick and place cancelled at {}'.format(result['failed_stage'])
    else:
        action = 'pick and place failed at {}'.format(result['failed_stage'])
    hub.log(by or 'someone', action, ok=result['success'], detail=result['message'], by=by_id)


mission.on_change = _mission_changed
mission.on_done = _mission_done
hub.on_lease_end = mission.cancel  # the lease ended while braco_mission had the arm


async def _pump():
    """Telemetry for everybody, plus the slower ROS panels and the lease clock."""
    loop = asyncio.get_running_loop()
    last_notice = None
    tick = 0
    while True:
        await asyncio.sleep(PUSH_PERIOD)
        tick += 1
        try:
            snapshot = arm.snapshot()
            hub.broadcast({'type': 'telemetry', 'data': snapshot})
            notice = snapshot.get('notice')
            if notice and notice != last_notice:
                last_notice = notice
                hub.log('arm', notice['text'], ok=False)

            if tick % HEALTH_EVERY == 0:
                await loop.run_in_executor(None, hub.tick)  # may call /arm/take_control
                mission.poll()
                data = await loop.run_in_executor(None, health.snapshot)
                text = json.dumps(data, sort_keys=True, default=str)
                if _latest.get('health', (None,))[0] != text:
                    _latest['health'] = (text, data)
                    hub.broadcast({'type': 'health', 'data': data})

            if tick % GRAPH_EVERY == 0:
                viewers = hub.clients_on('ros')
                if viewers:
                    data = await loop.run_in_executor(None, graph.snapshot)
                    hub.broadcast({'type': 'graph', 'data': data}, only=viewers)

            if tick % ECHO_EVERY == 0:
                for _topic, (viewers, payload) in graph.echoes().items():
                    hub.broadcast(dict(payload, type='echo'), only=viewers)
        except Exception as e:  # one bad snapshot must not stop the stream
            print('braco: pump error: {}'.format(e))


@asynccontextmanager
async def lifespan(_app):
    hub.bind(asyncio.get_running_loop())
    if ROS_ENABLED:
        health.start()
        camera.start()
    else:
        ros.bridge.error = 'ROS 2 disabled (BRACO_ROS=0)'
    arm.start()
    if ROS_ENABLED or isinstance(mission, MockPickPlace):
        mission.start()
    pump = asyncio.create_task(_pump())
    yield
    pump.cancel()
    arm.close()
    ros.bridge.close()


app = FastAPI(title='braco', lifespan=lifespan)


# ---- commands: every one goes through the hub (lease, one at a time, activity log) ----


def _client(request):
    return request.headers.get('x-client-id') or None, (
        request.client.host if request.client else None
    )


def command(request, action, fn, operator=True):
    cid, ip = _client(request)
    try:
        return hub.run(cid, action, fn, operator=operator, ip=ip)
    except LockedError as e:
        raise HTTPException(status_code=423, detail=str(e)) from e
    except (BusyError, MissionBusyError, RefusedError, RestingError, StoppedError) as e:
        raise HTTPException(status_code=409, detail=str(e)) from e
    except ValueError as e:
        raise HTTPException(status_code=422, detail=str(e)) from e
    except NotImplementedError as e:
        raise HTTPException(status_code=501, detail=str(e)) from e
    except Exception as e:
        raise HTTPException(status_code=503, detail=str(e)) from e


def capable(name):
    if name not in arm.snapshot().get('capabilities', []):
        raise NotImplementedError("'{}' is not available with this arm source".format(name))


@app.get('/api/status')
def status():
    return arm.snapshot()


@app.post('/api/stop')
def stop(request: Request):
    """Anyone may stop the arm, operator or not."""
    command(request, 'STOP', arm.stop_motion, operator=False)
    return {'ok': True}


@app.post('/api/release_stop')
def release_stop(request: Request):
    """Release a latched STOP (ADR-0005); 409 inside the 3 s hold. The arm does not move.

    Anyone, like STOP: while latched arm_driver refuses take_control, so nobody holds the lease.
    """

    def run():
        capable('release_stop')
        arm.release_stop()

    command(request, 'release STOP', run, operator=False)
    return {'ok': True}


@app.post('/api/pose/{name}')
def pose(name: str, request: Request):
    """Move to a fixed pose at the shared speed."""
    if name not in POSES:
        raise HTTPException(status_code=404, detail='unknown pose')
    speed = hub.speed
    command(request, 'pose {} (speed {})'.format(name, speed), lambda: arm.go_to_pose(name, speed))
    return {'ok': True, 'pose': name, 'angles': POSES[name], 'speed': speed}


@app.post('/api/wake')
def wake(request: Request):
    """Leave rest mode and power the servos on: every joint locks where it is."""
    command(request, 'wake up', arm.wake_up)
    return {'ok': True}


class JointMove(BaseModel):
    angle: float


@app.post('/api/joint/{index}')
def joint(index: int, move: JointMove, request: Request):
    """Move one joint (1-6) inside its joint limits."""
    if not 1 <= index <= 6:
        raise HTTPException(status_code=404, detail='joint must be 1-6')
    lo, hi = JOINT_LIMITS[index - 1]
    if not lo <= move.angle <= hi:
        raise HTTPException(
            status_code=422, detail='J{} must be between {} and {} degrees'.format(index, lo, hi)
        )
    speed = hub.speed
    command(
        request,
        'J{} -> {:g} deg (speed {})'.format(index, move.angle, speed),
        lambda: arm.move_joint(index - 1, move.angle, speed),
    )
    return {'ok': True, 'joint': index, 'angle': move.angle, 'speed': speed}


class Release(BaseModel):
    free: bool


@app.post('/api/joint/{index}/release')
def release_joint(index: int, body: Release, request: Request):
    """Free one joint (1-6) to move it by hand, or lock it again where it is."""
    if not 1 <= index <= 6:
        raise HTTPException(status_code=404, detail='joint must be 1-6')

    def run():
        capable('release')
        arm.release_joint(index - 1, body.free)

    command(request, 'J{} {}'.format(index, 'released' if body.free else 'locked'), run)
    return {'ok': True, 'joint': index, 'free': body.free}


@app.post('/api/release_all')
def release_all(request: Request):
    """Free the six joints where they are, without parking: the arm falls if nobody holds it."""

    def run():
        capable('release')
        arm.release_all()

    command(request, 'all joints released', run)
    return {'ok': True}


class Speed(BaseModel):
    value: int
    unlocked: bool = False  # the operator accepted the warning for speeds above the limit


@app.post('/api/speed')
def set_speed(body: Speed, request: Request):
    """The one speed everybody shares. Operator only; above 80 needs unlocked=true."""
    cid, _ip = _client(request)
    try:
        return hub.set_speed(cid, body.value, body.unlocked)
    except LockedError as e:
        raise HTTPException(status_code=423, detail=str(e)) from e
    except ValueError as e:
        raise HTTPException(status_code=422, detail=str(e)) from e


class Switch(BaseModel):
    on: bool


@app.post('/api/rest')
def rest(body: Switch, request: Request):
    """Rest mode on/off without moving (arm_driver refuses motion while on)."""

    def run():
        capable('rest')
        arm.set_rest(body.on)

    command(request, 'rest mode ' + ('on' if body.on else 'off'), run)
    return {'ok': True, 'on': body.on}


class Gripper(BaseModel):
    closed: bool


@app.post('/api/gripper')
def gripper(body: Gripper, request: Request):
    def run():
        capable('gripper')
        arm.set_gripper(body.closed)

    command(request, 'gripper ' + ('close' if body.closed else 'open'), run)
    return {'ok': True, 'closed': body.closed}


class Led(BaseModel):
    r: int = Field(ge=0, le=255)
    g: int = Field(ge=0, le=255)
    b: int = Field(ge=0, le=255)


@app.post('/api/led')
def led(body: Led, request: Request):
    def run():
        capable('led')
        arm.set_led(body.r, body.g, body.b)

    command(request, 'LED #{:02x}{:02x}{:02x}'.format(body.r, body.g, body.b), run)
    return {'ok': True}


# ---- pick and place (braco_mission) --------------------------------------------------


class Point(BaseModel):
    """A tcp position in the planning frame (world: the table surface under the arm), metres."""

    x: float
    y: float
    z: float


class PickPlaceGoal(BaseModel):
    pick: Point
    place: Point
    approach_m: float = APPROACH_DEFAULT_M


@app.get('/api/pick_place')
def pick_place_state():
    return mission.snapshot()


@app.post('/api/pick_place')
def pick_place(body: PickPlaceGoal, request: Request):
    """Pick at one point and place at the other, tool pointing down. Operator only.

    Returns once braco_mission accepted the goal; the stages and the result come over /ws
    (`mission`). arm_driver's control is lent to braco_mission until the goal ends.
    """
    cid, _ip = _client(request)
    pick = (body.pick.x, body.pick.y, body.pick.z)
    place = (body.place.x, body.place.y, body.place.z)

    def run():
        s = arm.snapshot()
        if not s.get('connected'):
            raise RuntimeError(s.get('error') or 'the arm is not connected')
        check_not_stopped(s.get('stopped'))
        check_awake(s.get('resting'))
        check_locked(s.get('released'))
        hub.lend(cid, MISSION_BORROWER)
        try:
            mission.run(pick, place, body.approach_m, by=hub.name_of(cid), by_id=cid)
        except Exception:
            hub.give_back()
            raise

    mm = lambda p: '({:.0f}, {:.0f}, {:.0f}) mm'.format(*(1000 * v for v in p))  # noqa: E731
    command(request, 'pick and place {} -> {}'.format(mm(pick), mm(place)), run)
    return mission.snapshot()


@app.post('/api/pick_place/cancel')
def pick_place_cancel(request: Request):
    """Cancel the running goal (operator only; STOP works for everybody)."""
    cid, ip = _client(request)
    try:
        cancelled = hub.run(cid, 'pick and place cancel', mission.cancel, ip=ip, while_lent=True)
    except LockedError as e:
        raise HTTPException(status_code=423, detail=str(e)) from e
    return {'ok': True, 'cancelled': cancelled}


# ---- control lease ------------------------------------------------------------------


@app.post('/api/control/take')
def take_control(request: Request):
    cid, _ip = _client(request)
    try:
        hub.take(cid)
    except LockedError as e:
        raise HTTPException(status_code=423, detail=str(e)) from e
    except ControlError as e:  # the joystick or zero/park has the arm
        raise HTTPException(status_code=409, detail=str(e)) from e
    except Exception as e:  # arm_driver not reachable
        raise HTTPException(status_code=503, detail=str(e)) from e
    return hub.lease()


@app.post('/api/control/release')
def release_control(request: Request):
    cid, _ip = _client(request)
    hub.release(cid)
    return hub.lease()


@app.get('/api/session')
def session():
    return {'clients': hub.presence(), 'lease': hub.lease(), 'activity': hub.activity()}


# ---- ROS 2 ------------------------------------------------------------------------------


@app.get('/api/ros/health')
def ros_health():
    return health.snapshot()


@app.get('/api/ros/graph')
def ros_graph():
    return graph.snapshot()


# ---- camera -----------------------------------------------------------------------------


@app.get('/api/camera/status')
def camera_status():
    return camera.status()


@app.get('/api/camera/snapshot')
def camera_snapshot():
    _seq, jpeg = camera.latest()
    if jpeg is None:
        raise HTTPException(status_code=503, detail=camera.status()['error'])
    return Response(content=jpeg, media_type='image/jpeg', headers={'Cache-Control': 'no-store'})


@app.get('/api/camera/stream')
def camera_stream():
    """MJPEG for an <img>: ends when the camera goes offline (503 if it already is)."""
    if camera.latest()[1] is None:
        raise HTTPException(status_code=503, detail=camera.status()['error'])
    return StreamingResponse(
        camera.stream(),
        headers={'Cache-Control': 'no-store'},
        media_type='multipart/x-mixed-replace; boundary=' + BOUNDARY,
    )


# ---- 3D model ---------------------------------------------------------------------------


@app.get('/model/{path:path}')
def model_file(path: str, request: Request):
    """braco_description's urdf/braco.urdf and meshes/, for the page's 3D arm."""
    file = model.find(path)
    if file is None:
        raise HTTPException(status_code=404, detail='model file not found')
    status, body, headers = model.load(
        file, request.headers.get('accept-encoding', ''), request.headers.get('if-none-match', '')
    )
    return Response(content=body, status_code=status, headers=headers)


# ---- websockets ---------------------------------------------------------------------


@app.websocket('/ws')
async def live(ws: WebSocket):
    """The page's one connection: telemetry, presence, lease, activity, ROS panels.

    The browser's first message must be {"type": "hello", "id", "name", "page"}.
    """
    await ws.accept()
    loop = asyncio.get_running_loop()
    queue = new_queue()
    cid = None
    sender = None
    try:
        hello = await ws.receive_json()
        if not isinstance(hello, dict) or hello.get('type') != 'hello' or not hello.get('id'):
            await ws.close(code=4400)
            return
        cid = str(hello['id'])[:64]
        ip = ws.client.host if ws.client else None
        for message in hub.connect(cid, hello.get('name'), ip, queue):
            await ws.send_json(message)
        await ws.send_json({'type': 'telemetry', 'data': arm.snapshot()})
        await ws.send_json({'type': 'mission', 'data': mission.snapshot()})
        if 'health' in _latest:
            await ws.send_json({'type': 'health', 'data': _latest['health'][1]})
        hub.set_page(cid, hello.get('page'))
        sender = asyncio.create_task(drain(queue, ws.send_json))
        while True:
            message = await ws.receive_json()
            if not isinstance(message, dict):
                continue
            kind = message.get('type')
            if kind == 'ui':
                hub.ui(cid, message.get('state'))
            elif kind == 'page':
                hub.set_page(cid, message.get('page'))
                if message.get('page') == 'ros':
                    data = await loop.run_in_executor(None, graph.snapshot)
                    queue.put_nowait({'type': 'graph', 'data': data})
            elif kind == 'rename':
                hub.rename(cid, message.get('name'))
            elif kind == 'watch' and message.get('topic'):
                topic = str(message['topic'])
                error = await loop.run_in_executor(None, graph.watch, topic, cid)
                if error:
                    queue.put_nowait({'type': 'echo', 'topic': topic, 'error': error})
            elif kind == 'unwatch' and message.get('topic'):
                graph.unwatch(str(message['topic']), cid)
    except (WebSocketDisconnect, RuntimeError, ValueError):
        pass
    finally:
        if sender is not None:
            sender.cancel()
        if cid is not None:
            hub.disconnect(cid, queue)
            graph.drop_viewer(cid)


@app.websocket('/ws/telemetry')
async def telemetry(ws: WebSocket):
    """Bare snapshot stream (older pages and scripts)."""
    await ws.accept()
    try:
        while True:
            await ws.send_json(arm.snapshot())
            await asyncio.sleep(PUSH_PERIOD)
    except (WebSocketDisconnect, RuntimeError):
        pass


# ---- docs and sprints ---------------------------------------------------------------


@app.get('/api/docs')
def list_docs():
    return docs.list_docs()


@app.get('/api/docs/{path:path}', response_class=PlainTextResponse)
def read_doc(path: str):
    text = docs.read_doc(path)
    if text is None:
        raise HTTPException(status_code=404, detail='document not found')
    return text


@app.get('/api/sprints')
def sprints(refresh: bool = False):
    return github.sprints(force=refresh)


class PageFiles(StaticFiles):
    """The page's files, checked by the browser on every load (304 when unchanged).

    Without Cache-Control the browser guesses how long its copy is good, and keeps running the old
    JavaScript after an update of the page.
    """

    async def get_response(self, path, scope):
        response = await super().get_response(path, scope)
        response.headers['Cache-Control'] = 'no-cache'
        return response


app.mount('/', PageFiles(directory=str(STATIC), html=True), name='static')
