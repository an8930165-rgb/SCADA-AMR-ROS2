"""Kích hoạt lifecycle theo nhóm; kiểm tra kết quả và thử lại có giới hạn."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node
from lifecycle_msgs.msg import Transition
from std_srvs.srv import Trigger
import json
import rclpy
import time

# 2. Luồng xử lý và các khối chức năng.
UNCONFIGURED, INACTIVE, ACTIVE, FINALIZED = 1, 2, 3, 4

class StartupError(RuntimeError):
    """Không thể xác nhận một nhóm đã active; caller phải giữ khóa điều khiển."""

class RetryableStartupError(StartupError):
    """Lỗi RPC tạm thời hoặc lần chuyển trạng thái bị từ chối."""

class TransitionStillRunning(StartupError):
    """Chưa biết manager đã xong RPC trước: tuyệt đối không gửi chuyển đổi mới."""

def start_group(io, manager, targets, attempts=3):
    """Đọc trạng thái thật rồi chọn STARTUP/RESUME; io giữ giao tiếp ROS riêng.

    Hàm chỉ dùng trong giai đoạn chưa mở quyền điều khiển. Khi activation dở
    dang, đưa cả nhóm về active, PAUSE qua chính manager để nhả bond cũ, rồi
    RESUME để manager tạo lại bond. Không dùng RESET mù vì Humble sẽ từ chối
    DEACTIVATE đối với node chưa active.
    """
    last_error = None
    for attempt in range(1, attempts + 1):
        try:
            io.online(manager, targets)
            states = io.states(targets)
            # is_active dùng cùng callback group với manage_nodes. Adapter
            # sẽ chặn phục hồi nếu request chuyển trạng thái trước vẫn mơ hồ.
            managed_active = io.manager_active(manager)
            if any(s == FINALIZED for s in states.values()):
                raise StartupError(f'{manager}: node finalized: {states}')
            if any(s not in (UNCONFIGURED, INACTIVE, ACTIVE) for s in states.values()):
                raise RetryableStartupError(f'{manager}: transition in progress: {states}')
            if all(s == ACTIVE for s in states.values()) and managed_active:
                io.ready(manager)
                return

            if all(s == UNCONFIGURED for s in states.values()):
                command = 'STARTUP'
            elif ACTIVE not in states.values() and UNCONFIGURED in states.values():
                # Configure dở: chưa có bond activation. Cleanup đúng các
                # node inactive, theo thứ tự ngược, rồi STARTUP lại từ đầu.
                for target in reversed(targets):
                    if states[target] == INACTIVE:
                        io.change(target, 'CLEANUP')
                if any(s != UNCONFIGURED for s in io.states(targets).values()):
                    raise RetryableStartupError(f'{manager}: cleanup not confirmed')
                command = 'STARTUP'
            else:
                if UNCONFIGURED in states.values():
                    raise StartupError(f'{manager}: inconsistent active/unconfigured group: {states}')
                # Một phần activation thành công hoặc ACK cuối bị mất. Mọi
                # node đã configure. Hoàn tất activation trước khi PAUSE để
                # manager có thể deactivate toàn nhóm và xóa bond_map cũ.
                for target in targets:
                    if states[target] == INACTIVE:
                        io.change(target, 'ACTIVATE')
                if any(s != ACTIVE for s in io.states(targets).values()):
                    raise RetryableStartupError(f'{manager}: activation not confirmed')
                # Kể cả cả nhóm inactive cũng đi qua PAUSE có xác nhận: một
                # ACK DEACTIVATE cũ bị mất có thể để lại bond_map trong manager.
                if not io.manage(manager, 'PAUSE'):
                    raise RetryableStartupError(f'{manager}: PAUSE failed')
                if any(s != INACTIVE for s in io.states(targets).values()):
                    raise RetryableStartupError(f'{manager}: pause not confirmed')
                command = 'RESUME'

            if not io.manage(manager, command):
                raise RetryableStartupError(f'{manager}: {command} returned false')
            if (any(s != ACTIVE for s in io.states(targets).values()) or
                    not io.manager_active(manager)):
                raise RetryableStartupError(f'{manager}: active state/bond manager not confirmed')
            io.ready(manager)
            return
        except RetryableStartupError as error:
            last_error = error
            io.retry(manager, attempt, attempts, error)
            if attempt < attempts:
                io.pause(1.)
    raise StartupError(f'{manager}: failed after {attempts} attempts: {last_error}')

def wait_result(node, future, timeout):
    """Chờ hữu hạn. Caller quản lý pending request theo tính chất đọc/ghi."""
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RetryableStartupError('Lifecycle request timed out')
    try:
        result = future.result()
    except Exception as error:
        raise RetryableStartupError(str(error)) from error
    if result is None:
        raise RetryableStartupError('Empty lifecycle response')
    return result

class RosLifecycleIO:
    """Client tồn tại suốt một nhóm để DDS có thời gian ghép request/reply."""

    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, node, request_timeout=120.):
        self.node, self.request_timeout = node, request_timeout
        self.clients = {}

    def client(self, kind, name):
        key = (kind, name)
        if key not in self.clients:
            self.clients[key] = self.node.create_client(kind, name)
        return self.clients[key]

    @staticmethod
    def discard(client, future):
        # Hủy future local không hủy thao tác đã tới service server.
        if not future.done():
            future.cancel()
        client.remove_pending_request(future)

    # TRUY VẤN: tạo phản hồi cho SCADA từ trạng thái hiện có; đây không phải yêu cầu cho robot di chuyển.
    def query(self, client, request, timeout=4.):
        try:
            future = client.call_async(request)
        except RuntimeError as error:
            raise RetryableStartupError(str(error)) from error
        try:
            return wait_result(self.node, future, timeout)
        finally:
            self.discard(client, future)

    def online(self, manager, targets):
        required = [self.client(ManageLifecycleNodes, manager+'/manage_nodes'),
                    self.client(Trigger, manager+'/is_active')]
        for target in targets:
            required.extend([self.client(GetState, target+'/get_state'),
                             self.client(ChangeState, target+'/change_state')])
        deadline = time.monotonic()+45.
        while not all(c.service_is_ready() for c in required):
            if time.monotonic() >= deadline:
                raise RetryableStartupError(f'{manager}: lifecycle services not ready')
            rclpy.spin_once(self.node, timeout_sec=.1)
        # Hai lượt nhận trạng thái ổn định thay cho một khoảng sleep cố định.
        self.states(targets)
        self.pause(.2)

    def states(self, targets):
        """Gửi các GetState song song; một node chậm không nối dài N lần timeout."""
        requests = [(target, self.client(GetState, target+'/get_state')) for target in targets]
        pending = []
        deadline = time.monotonic()+4.
        try:
            for target, client in requests:
                try:
                    pending.append((target, client, client.call_async(GetState.Request())))
                except RuntimeError as error:
                    raise RetryableStartupError(f'{target}: {error}') from error
            while not all(f.done() for _, _, f in pending) and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=.05)
            values = {}
            for target, _, future in pending:
                if not future.done() or future.cancelled():
                    raise RetryableStartupError(f'{target}: get_state timeout')
                try:
                    values[target] = future.result().current_state.id
                except Exception as error:
                    raise RetryableStartupError(f'{target}: {error}') from error
            return values
        finally:
            for _, client, future in pending:
                self.discard(client, future)

    def manager_active(self, manager):
        return self.query(self.client(Trigger, manager+'/is_active'), Trigger.Request()).success

    def manage(self, manager, command):
        client = self.client(ManageLifecycleNodes, manager+'/manage_nodes')
        request = ManageLifecycleNodes.Request()
        request.command = getattr(ManageLifecycleNodes.Request, command)
        try:
            future = client.call_async(request)
        except RuntimeError as error:
            raise RetryableStartupError(str(error)) from error
        try:
            try:
                return wait_result(self.node, future, self.request_timeout).success
            except RetryableStartupError:
                # Timeout ACK không chứng minh thao tác đã bị hủy. Trigger
                # cùng callback group sẽ chờ thao tác đang chạy ở server,
                # nhưng không loại trừ request cũ vẫn đang trễ trên mạng.
                barrier = self.client(Trigger, manager+'/is_active')
                try:
                    self.query(barrier, Trigger.Request(), timeout=15.)
                except RetryableStartupError as error:
                    raise TransitionStillRunning(
                        f'{manager}: previous lifecycle request still uncertain; no retry sent') from error
                if future.done() and not future.cancelled() and future.exception() is None:
                    return future.result().success
                raise TransitionStillRunning(
                    f'{manager}: lifecycle reply missing; late delivery remains possible; no retry sent')
        finally:
            self.discard(client, future)

    def change(self, target, command):
        request = ChangeState.Request()
        request.transition.id = getattr(Transition, 'TRANSITION_'+command)
        result = self.query(self.client(ChangeState, target+'/change_state'), request, timeout=15.)
        if not result.success:
            raise RetryableStartupError(f'{target}: {command} failed')

    def pause(self, seconds):
        deadline = time.monotonic()+seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=min(.1, max(0., deadline-time.monotonic())))

    def ready(self, manager):
        self.node.get_logger().info('Startup ready: '+manager)

    def retry(self, manager, attempt, attempts, error):
        self.node.get_logger().warning(f'Startup {manager}: attempt {attempt}/{attempts}: {error}')

def fleet_startup_main(args=None):
    """Lỗi sau số lần thử hữu hạn giữ NAV để chẩn đoán; launch chưa mở readiness."""
    rclpy.init(args=args)
    node = Node('warehouse_fleet_startup')
    try:
        groups = json.loads(node.declare_parameter('groups_json', '[]').value)
        attempts = node.declare_parameter('attempts', 3).value
        if (not isinstance(groups, list) or not groups or type(attempts) is not int or
                not 1 <= attempts <= 5):
            raise StartupError('Invalid startup groups/attempts')
        io = RosLifecycleIO(node)
        for manager, targets in groups:
            if not isinstance(manager, str) or not isinstance(targets, list) or not targets:
                raise StartupError('Invalid lifecycle group')
            start_group(io, manager, targets, attempts=attempts)
        return 0
    except StartupError as error:
        node.get_logger().error('Startup blocked: '+str(error))
        return 2
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
