"""Thống kê factory: quan sát → tích lũy SQLite → ảnh báo cáo chỉ đọc cho SCADA.

Đọc theo thứ tự: classify (một trạng thái/xe), ingest (không đếm goal Nav2),
report (lọc thời gian thực), AnalyticsService (I/O nền, không chặn gateway).
"""
import copy
import json
import math
import queue
import sqlite3
import threading
import time
import uuid
from collections import OrderedDict
from pathlib import Path
from warehouse_udp_bridge.factory.production.waits import WaitHistory, MEASUREMENT

# Chỉ số vị trí cố định trên dây; hai phía C#/Python dùng cùng thứ tự này.
STATES = ('work', 'traffic', 'station', 'idle', 'charge', 'fault', 'manual', 'unknown')

def classify(robot, fresh=True):
    """Thiếu chứng cứ không được suy ra rảnh/lỗi. Mỗi khoảng chỉ thuộc một nhóm."""
    if not fresh or not robot.get('fresh') or not robot.get('clock'):
        return 'unknown'
    if robot.get('manual'):
        return 'manual'
    if robot.get('fault') or robot.get('recovering'):
        return 'fault'
    if robot.get('traffic_wait'):
        return 'traffic'
    if robot.get('charging'):
        return 'charge'
    phase = robot.get('phase')
    if phase == 'request':
        return 'station'
    if phase == 'service' or (robot.get('task') and robot.get('moving')):
        return 'work'
    if robot.get('task'):
        return 'unknown'
    return 'idle' if robot.get('ready') else 'unknown'

class AnalyticsStore:
    """Chỉ worker sở hữu kết nối SQLite. Bucket 5 giây; không ghi mỗi gói telemetry.

    Task được nhận diện bởi (phiên, task_id); delivery mới là hoàn thành.
    Goal bị hủy/lập lại trong lúc phục hồi không trở thành chuyến mới hay chuyến lỗi.
    """
    def __init__(self, path):
        self.db = sqlite3.connect(str(path))
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.executescript('''
        CREATE TABLE IF NOT EXISTS sessions(id TEXT PRIMARY KEY, start REAL);
        CREATE TABLE IF NOT EXISTS buckets(session TEXT,robot TEXT,role TEXT,t REAL,
            begin REAL,end REAL,seconds TEXT,loaded REAL,empty REAL,PRIMARY KEY(session,robot,role,t));
        CREATE INDEX IF NOT EXISTS bucket_time ON buckets(t);
        CREATE INDEX IF NOT EXISTS bucket_end ON buckets(end);
        CREATE TABLE IF NOT EXISTS tasks(session TEXT,id TEXT,robot TEXT,role TEXT,
            start REAL,end REAL,status TEXT,elapsed REAL,PRIMARY KEY(session,id));
        CREATE INDEX IF NOT EXISTS task_end ON tasks(end);
        CREATE TABLE IF NOT EXISTS events(session TEXT,id TEXT,robot TEXT,role TEXT,
            t REAL,kind TEXT,value REAL,PRIMARY KEY(session,id));
        CREATE INDEX IF NOT EXISTS event_time ON events(t);
        CREATE TABLE IF NOT EXISTS cursors(session TEXT PRIMARY KEY,seq INTEGER);
        ''')
        self.wait_history = WaitHistory(self.db)
        self.previous = None
        self.last_commit = 0.
        self.last_cleanup = 0.
        self.waits = {}
        self.queue_since = {}
        self.current_session = None
        self.updated = 0.
        self.pending = 0
        self.oldest = 0.

    def _event(self, session, ident, robot, role, utc, kind, value=1.):
        self.db.execute('INSERT OR IGNORE INTO events VALUES(?,?,?,?,?,?,?)',
                        (session, ident, robot, role, utc, kind, value))

    def _interval(self, session, robot, role, start, end, state, loaded=0., empty=0.):
        # Chia đúng biên bucket; lọc theo phút/ngày không cộng nhầm toàn bộ một phiên.
        duration = end-start
        if duration <= 0:
            return
        while start < end-1e-7:
            bucket = math.floor(start/5.)*5.
            stop = end if state == 'unknown' and duration>60 else min(end, bucket+5.)
            fraction = (stop-start)/duration
            key = (session, robot, role, bucket)
            old = self.db.execute('SELECT begin,end,seconds,loaded,empty FROM buckets WHERE session=? AND robot=? AND role=? AND t=?', key).fetchone()
            values = json.loads(old[2]) if old else [0.]*8
            values[STATES.index(state)] += stop-start
            self.db.execute('INSERT OR REPLACE INTO buckets VALUES(?,?,?,?,?,?,?,?,?)',
                key+(min(old[0],start) if old else start, max(old[1],stop) if old else stop,
                      json.dumps(values), (old[3] if old else 0.)+loaded*fraction,
                      (old[4] if old else 0.)+empty*fraction))
            start = stop

    def ingest(self, frame):
        session, utc, mono = frame['session'], frame['utc'], frame['mono']
        if not session:
            return
        self.db.execute('INSERT OR IGNORE INTO sessions VALUES(?,?)', (session, utc))
        self.current_session, self.updated = session, utc
        self.wait_history.ingest(frame)
        prior = self.previous if self.previous and self.previous['session'] == session else None
        if prior:
            dt = max(0., mono-prior['mono'])
            # Thời gian thực đơn điệu; bước nhảy UTC hoặc khoảng mất nguồn là unknown.
            valid_time = 0 < dt <= 1.5 and abs(utc-prior['utc']-dt) < .25
            for key, robot in frame['robots'].items():
                old = prior['robots'].get(key, {})
                state = classify(old, prior['fresh']) if valid_time else 'unknown'
                distance = 0.
                if valid_time and state != 'unknown' and classify(robot, frame['fresh']) != 'unknown' and old.get('pose') and robot.get('pose') and old.get('epoch') == robot.get('epoch'):
                    delta = math.dist(old['pose'][:2], robot['pose'][:2])
                    if old.get('distance_total') is not None and robot.get('distance_total') is not None:
                        # Ưu tiên bộ đếm quãng đường tại nguồn (30 Hz), kể cả lúc đi cong.
                        delta = robot['distance_total']-old['distance_total']
                    # Không nối qua teleport/đặt lại pose, restart hoặc khoảng mẫu bị mất.
                    if 0 <= delta <= dt*.8+.02:
                        distance = delta
                self._interval(session, key, old.get('role', robot['role']), utc-dt, utc, state,
                               distance if old.get('cargo') else 0., distance if not old.get('cargo') else 0.)
                now_state = classify(robot, frame['fresh'])
                if now_state == 'traffic':
                    if key not in self.waits:
                        self.waits[key] = (mono, utc, robot['role'])
                        self._event(session, 'wait:'+key+':'+str(utc), key, robot['role'], utc, 'traffic_count')
                elif key in self.waits:
                    since, started, role = self.waits.pop(key)
                    stop_mono,stop_utc = (mono,utc) if valid_time and now_state!='unknown' else (prior['mono'],prior['utc'])
                    self._event(session, 'wait_end:'+key+':'+str(stop_utc), key, role, stop_utc,
                                'max_wait', max(0., stop_mono-since))
                if now_state == 'fault' and robot.get('recovering') and not old.get('recovering'):
                    self._event(session, 'recovery:'+key+':'+str(utc), key, robot['role'], utc, 'recovery')
                # Chỉ kết thúc thất bại khi job biến mất; fault giữ lại để tiếp tục chưa phải kết quả cuối.
                if old.get('task') and old['task'] != robot.get('task'):
                    self.db.execute("UPDATE tasks SET status=?,end=? WHERE session=? AND id=? AND status='active'",
                                    ('failed' if old.get('phase')=='fault' else 'unknown', utc, session, old['task']))
        else:
            self.waits.clear()
            self.queue_since.clear()
            # Monitor mở lại cùng phiên: khoảng không quan sát không biến thành idle.
            last = self.db.execute('SELECT MAX(end) FROM buckets WHERE session=?', (session,)).fetchone()[0]
            if last is not None and utc > last:
                for key, r in frame['robots'].items():
                    self._interval(session, key, r['role'], last, utc, 'unknown')
        cursor = self.db.execute('SELECT seq FROM cursors WHERE session=?', (session,)).fetchone()
        cursor = cursor[0] if cursor else 0
        for event in frame.get('events', []):
            if event['seq'] <= cursor:
                continue
            key, task, kind = event['robot'], event['task'], event['kind']
            r = frame['robots'].get(key, {})
            role = r.get('role', 'any')
            at = event.get('utc_ms', int(utc*1000))/1000.
            if kind == 'assigned':
                self.db.execute("INSERT OR IGNORE INTO tasks VALUES(?,?,?,?,?,NULL,'active',NULL)",
                                (session, task, key, role, at))
            if kind == 'delivery':
                start = event.get('start_utc_ms', event.get('utc_ms', int(utc*1000)))/1000.
                elapsed = event.get('elapsed_ms')
                elapsed = max(0., elapsed/1000.) if elapsed is not None else None
                # Chuyến đã tồn tại giữ vai trò lúc nhận việc; reconnect không đếm delivery lần hai.
                self.db.execute("INSERT OR IGNORE INTO tasks VALUES(?,?,?,?,?,NULL,'active',NULL)",
                                (session, task, key, role, start))
                self.db.execute("UPDATE tasks SET end=?,status='succeeded',elapsed=? WHERE session=? AND id=?", (at, elapsed, session, task))
            if kind == 'manual_takeover':
                self._event(session, 'event:'+str(event['seq']), key, role, at, 'intervention')
            if kind == 'auto_cancel' and key:
                job = frame['robots'].get(key, {})
                canceled = job.get('task') or (prior or {}).get('robots', {}).get(key, {}).get('task')
                if canceled:
                    self.db.execute("UPDATE tasks SET end=?,status='canceled' WHERE session=? AND id=? AND status!='succeeded'", (at, session, canceled))
            cursor = event['seq']
        self.db.execute('INSERT OR REPLACE INTO cursors VALUES(?,?)', (session, cursor))
        for key, r in frame['robots'].items():
            if r.get('task'):
                self.db.execute("INSERT OR IGNORE INTO tasks VALUES(?,?,?,?,?,NULL,'active',NULL)",
                    (session, r['task'], key, r['role'], r.get('assigned', utc)))
                if r.get('reason') == 'operator_canceled':
                    self.db.execute("UPDATE tasks SET end=?,status='canceled' WHERE session=? AND id=? AND status!='succeeded'", (utc, session, r['task']))
        ready = set(frame.get('queue', []))
        self.queue_since = {edge:self.queue_since.get(edge, mono) for edge in ready}
        self.pending = len(ready)
        self.oldest = max((mono-t for t in self.queue_since.values()), default=0.)
        self.previous = frame
        if mono-self.last_commit >= 5.:
            self.db.commit()
            self.last_commit = mono
        if utc-self.last_cleanup >= 3600.:
            # Giữ 90 ngày; chỉ dọn ở worker, không nằm trong vòng Nav2/UDP.
            cutoff = utc-90*86400
            for table, col in (('buckets','t'), ('tasks','end'), ('events','t'), ('wait_history','start'), ('wait_measurement','end')):
                self.db.execute('DELETE FROM '+table+' WHERE '+col+' < ?', (cutoff,))
            self.last_cleanup = utc

    def report(self, scope, start, end, role='all'):
        if not self.current_session or not self.previous:
            raise ValueError('analytics_not_ready')
        session = self.current_session
        if scope == 'session':
            start = self.db.execute('SELECT start FROM sessions WHERE id=?', (session,)).fetchone()[0]
        end = min(end, self.updated)
        start = min(start, end)
        rows = OrderedDict()
        def row(key, last_role):
            if key not in rows:
                rows[key] = dict(robot=key, role=last_role, seconds=[0.]*8, distance=[0.,0.],
                                 counts=[0]*6, duration=[0.,0], p95=None, max_wait=0.)
            return rows[key]
        for key, r in self.previous['robots'].items():
            if role == 'all' or r['role'] == role:
                row(key, r['role'])
        query = 'SELECT session,robot,role,begin,end,seconds,loaded,empty FROM buckets WHERE end>? AND begin<?'
        for sess, key, assigned_role, begin, stop, seconds, loaded, empty in self.db.execute(query, (start, end)):
            if scope == 'session' and sess != session or role != 'all' and assigned_role != role:
                continue
            fraction = max(0., min(end,stop)-max(start,begin))/max(.000001,stop-begin)
            r = row(key, assigned_role)
            r['seconds'] = [a+b*fraction for a,b in zip(r['seconds'], json.loads(seconds))]
            r['distance'][0] += loaded*fraction
            r['distance'][1] += empty*fraction
        durations = {}
        for sess,key,assigned_role,status,elapsed in self.db.execute('SELECT session,robot,role,status,elapsed FROM tasks WHERE end>=? AND end<?', (start,end+.000001)):
            if scope == 'session' and sess != session or role != 'all' and assigned_role != role:
                continue
            r = row(key, assigned_role)
            if status in ('succeeded','failed','canceled'):
                r['counts'][('succeeded','failed','canceled').index(status)] += 1
            if status == 'succeeded' and elapsed is not None:
                durations.setdefault(key, []).append(elapsed)
                r['duration'][0] += elapsed
                r['duration'][1] += 1
        for sess,key,assigned_role,at,kind,value in self.db.execute("SELECT session,robot,role,t,kind,value FROM events WHERE (t>=? AND t<?) OR (kind='max_wait' AND t>? AND t-value<?)", (start,end+.000001,start,end)):
            if scope == 'session' and sess != session or role != 'all' and assigned_role != role:
                continue
            r = row(key, assigned_role)
            if kind == 'max_wait':
                r['max_wait'] = max(r['max_wait'], max(0., min(end,at)-max(start,at-value)))
            elif kind in ('recovery','intervention','traffic_count'):
                r['counts'][('recovery','intervention','traffic_count').index(kind)+3] += int(value)
        for key,r in rows.items():
            samples = sorted(durations.get(key, []))
            r['p95'] = samples[max(0,math.ceil(.95*len(samples))-1)] if samples else None
            if key in self.waits:
                since,at,assigned_role = self.waits[key]
                if role == 'all' or role == assigned_role:
                    r['max_wait'] = max(r['max_wait'], max(0.,min(end,self.updated)-max(at,start)))
            for name in ('seconds','distance','duration'):
                r[name] = [round(v,3) for v in r[name]]
            r['max_wait'] = round(r['max_wait'],3)
        measured=self.wait_history.summary(session,scope,start,end,role)
        covered=self.wait_history.covered(session,scope,start,end)
        for key,r in rows.items():
            if key not in covered:continue
            r['wait']=measured.get(key,[0,0.,0.,0.,0])
            source=self.previous['robots'].get(key,{})
            if end<self.updated-.001:r['wait'][3]=0.
            elif (not self.previous['fresh'] or not source.get('fresh') or not source.get('clock')
                  or (source.get('wait') or {}).get('state')=='UNKNOWN'
                  or (source.get('wait') or {}).get('definition')!=MEASUREMENT):r['wait'][3]=-1.
        allowed = set(range(7)) if role=='all' else set(ROLE_EDGES[role])
        queued = [edge for edge in self.queue_since if edge in allowed]
        oldest = max((self.previous['mono']-self.queue_since[edge] for edge in queued),default=0.)
        return dict(session_id=session, from_ms=int(start*1000), to_ms=int(end*1000),
                    generated_ms=int(self.updated*1000), queued=len(queued), queue_live=end>=self.updated-.001,
                    oldest_wait_s=round(oldest,1), rows=list(rows.values()))

    def close(self):
        self.db.commit()
        self.db.close()


def build_frame(node, now=None, utc=None):
    """Sao chép nhẹ trên luồng runtime. Không truy vấn planner hay đọc SQLite ở đây."""
    data = node.warehouse.scheduler.data if node.warehouse.scheduler else None
    if data is None:
        return None
    image = node.image
    rows = {}
    for key in node.contexts:
        source = image.get('robots', {}).get(key, {})
        observation = source.get('observation', {})
        tele = source.get('telemetry', {})
        velocity = tele.get('velocity', {})
        job = data['jobs'].get(key, {})
        battery = node.battery.snapshot(key) if node.battery else {}
        flags = source.get('analytics', {})
        rows[key] = dict(role=data['roles'][key], task=job.get('id'),
            phase=job.get('phase'), reason=job.get('reason'),
            assigned=job.get('assigned_utc_ms', int((utc or time.time())*1000))/1000.,
            cargo=bool(data['cargo'].get(key)), pose=observation.get('pose'),
            distance_total=node.battery.samples.get(key,{}).get('distance_m') if node.battery and node.battery.fresh(key) else None,
            epoch=source.get('bridge'), fresh=bool(observation.get('fresh')),
            clock=tele.get('clock_state')=='running', ready=tele.get('nav', {}).get('ready') is True,
            moving=abs(velocity.get('linear') or 0.)>=.01 or abs(velocity.get('angular') or 0.)>=.02,
            manual=operator_mode(data,key)!='auto',
            fault=job.get('phase')=='fault' or battery.get('phase')=='fault',
            recovering=bool(flags.get('recovering')), traffic_wait=bool(flags.get('waiting')),
            wait=copy.deepcopy(flags.get('wait')),
            charging=battery.get('phase') in ('stopping','returning','starting_charge','charging','releasing'))
    active = {j['edge'] for j in data['jobs'].values()}
    waiting = [i for i in range(7) if i not in active and data['buffers'][i]['output']>0 and data['buffers'][i+1]['input']<2]
    return dict(session=data['session'], utc=time.time() if utc is None else utc,
                mono=time.monotonic() if now is None else now, fresh=node.image_fresh(),
                robots=rows, events=copy.deepcopy([e for e in data['events'] if e['seq']>getattr(node,'analytics_cursor',0)]), queue=waiting)


class AnalyticsService:
    """Hàng đợi có giới hạn + một worker. Không ảnh hưởng tính tuyến hoặc phát quyền."""
    def __init__(self, folder):
        Path(folder).mkdir(parents=True,exist_ok=True)
        self.path = Path(folder)/'analytics.sqlite3'
        self.queue = queue.Queue(maxsize=64)
        self.error = ''
        self.thread = threading.Thread(target=self._run, daemon=True, name='factory-analytics')
        self.thread.start()

    def _run(self):
        store = None
        pages = OrderedDict()
        try:
            store = AnalyticsStore(self.path)
            while True:
                item = self.queue.get()
                if item is None:
                    break
                kind, value, callback = item
                try:
                    if kind == 'sample':
                        store.ingest(value)
                    else:
                        q = value['request']
                        key = (q['client_id'], q['robot_id'], q.get('type','get_analytics'))
                        if q.get('type')=='get_wait_history':
                            self._wait_reply(store,pages,key,q,value,callback)
                            continue
                        if q['offset'] == 0:
                            snapshot = store.report(q['scope'],q['from_ms']/1000.,q['to_ms']/1000.,q.get('role','all'))
                            snapshot['snapshot_id'] = uuid.uuid4().hex
                            pages[key] = (time.monotonic(), snapshot, q['scope'],q['from_ms'],q['to_ms'],q.get('role','all'))
                            pages.move_to_end(key)
                            while len(pages)>32:
                                pages.popitem(last=False)
                        cached = pages.get(key)
                        if cached is None or time.monotonic()-cached[0]>15 or (q['offset'] and (q.get('snapshot_id')!=cached[1]['snapshot_id'] or cached[2:]!=(q['scope'],q['from_ms'],q['to_ms'],q.get('role','all')))):
                            raise ValueError('analytics_snapshot_expired')
                        snapshot = cached[1]
                        total = len(snapshot['rows'])
                        if not 0 <= q['offset'] < max(1,total):
                            raise ValueError('invalid_offset')
                        response = {k:v for k,v in snapshot.items() if k!='rows'}
                        response.update(type='analytics_page',offset=q['offset'],total=total,
                                        row=snapshot['rows'][q['offset']] if total else None)
                        callback(value,response)
                except Exception as error:
                    self.error = str(error)[:100]
                    if callback:
                        callback(value,dict(type='error',reason='analytics_'+str(error)[:70]))
        except Exception as error:
            self.error = str(error)[:100]
        finally:
            if store:
                store.close()

    def _wait_reply(self,store,pages,key,q,value,callback):
        # Worker SQLite tạo ảnh bất biến để các trang/Excel không trộn nhiều thời điểm.
        filters=(q['scope'],q['from_ms'],q['to_ms'],q.get('filter_robot','all'),q.get('status','all'),q.get('role','all'))
        if not q.get('snapshot_id'):
            start,end=q['from_ms']/1000.,min(q['to_ms']/1000.,store.updated)
            if q['scope']=='session':
                first=store.db.execute('SELECT start FROM sessions WHERE id=?',(store.current_session,)).fetchone()
                if first is None:raise ValueError('analytics_not_ready')
                start=first[0]
            start=min(start,end)
            rows=store.wait_history.rows(store.current_session,q['scope'],start,end,q.get('filter_robot','all'),q.get('status','all'),role=q.get('role','all'))
            snapshot=dict(session_id=store.current_session,snapshot_id=uuid.uuid4().hex,
                from_ms=int(start*1000),to_ms=int(end*1000),generated_ms=int(store.updated*1000),rows=rows)
            pages[key]=(time.monotonic(),snapshot,filters);pages.move_to_end(key)
            while len(pages)>8:pages.popitem(last=False)
        cached=pages.get(key)
        if (cached is None or time.monotonic()-cached[0]>120 or cached[2]!=filters or
                q.get('snapshot_id') and cached[1]['snapshot_id']!=q['snapshot_id']):raise ValueError('analytics_snapshot_expired')
        snapshot=cached[1];total=len(snapshot['rows'])
        if not 0<=q['offset']<max(1,total):raise ValueError('invalid_offset')
        response={k:v for k,v in snapshot.items() if k!='rows'}
        response.update(type='wait_history_page',offset=q['offset'],total=total,row=snapshot['rows'][q['offset']] if total else None)
        callback(value,response)

    def submit(self, kind, value, callback=None):
        if not self.thread.is_alive():
            self.error='analytics_unavailable'
            return False
        try:
            self.queue.put_nowait((kind,value,callback))
            return True
        except queue.Full:
            self.error='analytics_busy'
            return False

    def close(self):
        if not self.thread.is_alive():
            return
        try:
            self.queue.put(None,timeout=2.)
        except queue.Full:
            self.error='analytics_shutdown_busy'
            return
        self.thread.join(timeout=5.)

from warehouse_udp_bridge.factory.production.scheduler import operator_mode

from warehouse_udp_bridge.factory.production.inventory import ROLE_EDGES
