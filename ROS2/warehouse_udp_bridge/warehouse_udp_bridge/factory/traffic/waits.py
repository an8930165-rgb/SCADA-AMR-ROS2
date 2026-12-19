"""Đo dừng nhường giao thông; chỉ quan sát, không thay đổi quyền/vận tốc."""
from collections import deque
import math
import time
import uuid

MEASUREMENT = 'traffic_stop_v2'
CONFIRM_SECONDS = .3
STOP_LINEAR, STOP_ANGULAR = .01, .02


def stop_evidence(traffic, robot, mission, observation, velocity, now):
    """Đọc bằng chứng sẵn có: xe khác chặn cửa sổ gần + odom đứng yên.

    Không gọi planner hoặc tính lại giao cắt trong vòng quan trắc 10 Hz.
    Không dùng riêng chữ WAIT của gate, vì gate còn WAIT khi khởi tạo/phục hồi.
    """
    coordinator = getattr(traffic, 'coordinator', None)
    robots = getattr(coordinator, 'robots', {})
    own = robots.get(robot)
    values = [velocity.get(k) for k in ('linear', 'angular')]
    stopped = (bool(observation.get('fresh')) and
               all(type(v) in (int, float) and math.isfinite(v) for v in values) and
               abs(values[0]) < STOP_LINEAR and abs(values[1]) < STOP_ANGULAR)
    recovery = bool(getattr(coordinator, 'recovering', False) or
                    getattr(traffic, 'pair_recovery', None) or getattr(traffic, 'pair_backup', None) or
                    getattr(mission, 'native_backup', None) or getattr(mission, 'floor_escape', None))
    excluded = 'recovery_started' if recovery else 'navigation_changed' if getattr(mission, 'switching', False) else ''
    if own is None or coordinator is None:
        return dict(blocked=False, stopped=stopped, fresh=False, excluded=excluded)
    peers = tuple(getattr(own, 'blockers', ()))
    # Blockers do stale_fleet không phải bằng chứng có xe đang giành đường.
    fresh = (coordinator._fresh(own, now) and
             getattr(own, 'reason', '') != 'stale_fleet' and
             all(p in robots and p != robot and coordinator._fresh(robots[p], now) for p in peers))
    window = getattr(coordinator, 'windows', {}).get(robot)
    if window is not None and not excluded and not 0 <= now-getattr(coordinator, 'last_allocation', -math.inf) <= .6:
        fresh = False
    policy = getattr(traffic, 'motion', {}).get(robot)
    blocked = (fresh and not excluded and getattr(mission, 'route', None) is not None and
               not getattr(own, 'unsafe', False) and
               bool(peers) and window is not None and bool(window[2]) and
               0 <= now-getattr(coordinator, 'last_allocation', -math.inf) <= .6 and
               getattr(policy, 'mode', None) == 'WAIT')
    return dict(blocked=bool(blocked), stopped=stopped, fresh=bool(fresh), excluded=excluded)


class WaitRecorder:
    """Xác nhận dừng 0,3 s, rồi tính từ mẫu dừng đầu. Một khoảng = một ID.

    RUN/SLOW, hủy/đổi đích, phục hồi và mất nguồn có kết quả riêng.
    Giữ tám lượt kết thúc gần nhất để runtime đọc 2 Hz không bỏ lỡ chuyển tiếp.
    """
    def __init__(self):
        self.epoch, self.rows = uuid.uuid4().hex, {}

    @staticmethod
    def _close(row, end, utc, reason, interrupted=False):
        current = row['current']
        if current is not None and current['confirmed']:
            row['ended'].append(dict(id=current['id'], start_ms=current['start_ms'],
                end_ms=max(current['start_ms'], int(utc*1000)),
                ms=max(0, round((end-current['begin'])*1000)),
                status='interrupted' if interrupted else 'completed', mode=current['mode'], reason=reason))
        row['current'] = None  # Ứng viên ngắn chưa được xác nhận không thành một lượt.

    def observe(self, robot, mode, valid, active, mission, control_mode,
                reason='', interrupted=False, now=None, utc=None, *, traffic_blocked=False, stopped=False):
        now = time.monotonic() if now is None else now
        utc = time.time() if utc is None else utc
        row = self.rows.setdefault(robot, dict(current=None, ended=deque(maxlen=8),
            last=now, utc=utc, cause=None, cause_at=now))
        gap = (now-row['last'] > .6 or now < row['last'] or abs((utc-row['utc'])-(now-row['last'])) > .25)
        changed = row.get('mission') != mission
        current = row['current']
        if current and (gap or not valid or changed or interrupted or not active):
            lost = gap or not valid
            end, end_utc = (current['seen'], current['seen_utc']) if lost else (now, utc)
            why = 'source_lost' if lost else 'goal_changed' if changed else reason or ('canceled' if interrupted else 'finished')
            self._close(row, end, end_utc, why, lost or changed or interrupted)
        eligible = valid and active and not interrupted and mode == 'WAIT' and traffic_blocked and stopped
        current = row['current']
        if current and not eligible:
            # Chặn quyền thoáng mất một mẫu nhưng xe chưa được chạy: xác nhận nhả
            # 0,3 s để không tách một lần nhường liên tục thành nhiều lượt.
            if valid and active and mode == 'WAIT' and stopped and not interrupted:
                if not current['confirmed']:
                    row['current'] = None
                else:
                    if current.get('clear') is None:
                        current['clear'] = (now, utc)
                        current.update(seen=now, seen_utc=utc)
                    if now-current['clear'][0] >= CONFIRM_SECONDS-1e-9:
                        self._close(row, *current['clear'], 'released')
            else:
                self._close(row, now, utc, 'released' if mode in ('RUN', 'SLOW') else 'moved')
        if eligible:
            current = row['current']
            if current is None:
                current = row['current'] = dict(id=uuid.uuid4().hex, begin=now, start_ms=int(utc*1000),
                    mode=control_mode, confirmed=False, clear=None)
            current.update(seen=now, seen_utc=utc, clear=None)
            if now-current['begin'] >= CONFIRM_SECONDS-1e-9:
                current['confirmed'] = True
        current = row['current']
        waiting = current is not None and current['confirmed']
        cause = ('source' if active and not valid else 'wait' if waiting else 'planning' if active and
                 reason in ('planning_route', 'replanning', 'planner_retry', 'waiting_planner', 'initial_plan_pending') else 'none')
        if cause != row['cause'] or gap or changed:
            row['cause'], row['cause_at'] = cause, now
        row.update(last=now, utc=utc, mission=mission, mode=mode if valid and active else 'UNKNOWN' if active else 'IDLE')
        return self.snapshot(robot, now)

    def snapshot(self, robot, now=None):
        now = time.monotonic() if now is None else now
        row = self.rows.get(robot)
        if row is None or not 0 <= now-row['last'] <= .6:
            return dict(definition=MEASUREMENT, epoch=self.epoch, state='UNKNOWN', id=None, ms=0,
                        cause='source', cause_ms=0, current=None, ended=[])
        current = row['current']
        active = None if current is None or not current['confirmed'] else dict(id=current['id'],
            start_ms=current['start_ms'], end_ms=None, ms=max(0, round((current['seen']-current['begin'])*1000)),
            status='active', mode=current['mode'], reason='traffic_yield')
        return dict(definition=MEASUREMENT, epoch=self.epoch, state=row['mode'], id=active['id'] if active else None,
            ms=min(2147483647, active['ms']) if active else 0, cause=row['cause'],
            cause_ms=min(2147483647, active['ms'] if active else max(0, round((row['last']-row['cause_at'])*1000))),
            current=active, ended=list(row['ended']))
