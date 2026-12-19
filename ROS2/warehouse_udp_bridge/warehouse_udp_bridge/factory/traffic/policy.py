"""Các ngưỡng chuyển trạng thái RUN/SLOW/WAIT; không phát vận tốc trực tiếp."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from dataclasses import dataclass
import math

# 2. Luồng xử lý và các khối chức năng.
HORIZON = .9

STOP_DISTANCE = .5

RESUME_DISTANCE = .65

RESUME_STABLE_SECONDS = .3

DEADLOCK_SECONDS = 8.

WAIT_BODY_CLEARANCE = .60  # Khoảng cách tâm mong muốn khi vòng qua xe WAIT.

REPLAN_INTERVAL = 1.      # Mỗi xe tối đa một lần bắt đầu tính đường mỗi giây.

IDLE_REPLAN_INTERVAL = 5. # Thông thoáng thì tái dùng tuyến, định kỳ kiểm lại.

def needs_replan(elapsed, changed=False, blocked=False):
    """Một sự kiện cần phản ứng nhanh; không lặp planner khi tuyến vẫn tốt."""
    return elapsed >= REPLAN_INTERVAL and (changed or blocked or elapsed >= IDLE_REPLAN_INTERVAL)

def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

def prefix(points, distance):
    """Cắt polyline đúng độ dài, kể cả khi điểm cắt nằm giữa một cạnh."""
    if not points:
        return ()
    result = [tuple(points[0])]
    for a, b in zip(points, points[1:]):
        segment = math.dist(a, b)
        if segment <= 1e-9:
            continue
        if distance <= segment:
            result.append(tuple(a[i] + (b[i]-a[i])*max(0., distance)/segment for i in (0, 1)))
            return tuple(result)
        result.append(tuple(b))
        distance -= segment
    return tuple(result)

def ramp_velocity(previous, target, elapsed):
    """Giới hạn đổi v/omega theo max_accel của cấu hình Burger factory.

    Chỉ dùng khi chuyển động đã qua kiểm tra an toàn. Dừng do WAIT hoặc
    nguy cơ va chạm được gate ưu tiên trực tiếp, bỏ qua bước làm mượt này.
    """
    fraction = 1.
    for old, new, acceleration in zip(previous, target, (.5, 1.5)):
        change = abs(new-old)
        if change > 1e-9:
            fraction = min(fraction, acceleration*max(0., elapsed)/change)
    return tuple(old+fraction*(new-old) for old, new in zip(previous, target))

@dataclass
class MotionPolicy:
    """WAIT có độ trễ nhả để nhiễu pose không làm xe chạy/dừng liên tục."""
    mode: str = 'RUN'
    clear_since: object = None
    generation: int = 0

    def stop(self):
        """Mỗi lần vào WAIT có mã mới để ACK của lần chờ cũ không nhả quyền."""
        if self.mode != 'WAIT':
            self.generation += 1
        self.mode, self.clear_since = 'WAIT', None

    def update(self, granted, remaining, blocked, now, healthy=True):
        # Đích gần chỉ được miễn ngưỡng khi đã sở hữu TOÀN BỘ đoạn tới đích.
        required = min(HORIZON, remaining)
        complete = granted + .005 >= required and not blocked
        if not healthy:
            self.stop()
        elif self.mode == 'WAIT':
            can_resume = complete or granted >= RESUME_DISTANCE
            if not can_resume:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = now
            elif now-self.clear_since >= RESUME_STABLE_SECONDS:
                self.mode = 'RUN' if complete else 'SLOW'
                self.clear_since = None
        elif complete:
            self.mode, self.clear_since = 'RUN', None
        elif granted <= STOP_DISTANCE:
            self.stop()
        else:
            self.mode, self.clear_since = 'SLOW', None
        return self.mode

    @property
    def factor(self):
        return {'RUN': 1., 'SLOW': .5, 'WAIT': 0.}[self.mode]
