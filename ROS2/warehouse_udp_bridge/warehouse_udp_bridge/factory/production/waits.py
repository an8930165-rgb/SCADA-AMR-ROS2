"""Sổ WAIT SQLite: lưu từng lượt và tổng hợp, độc lập nhóm thời gian thủ công."""
import math
from warehouse_udp_bridge.factory.traffic.waits import MEASUREMENT


class WaitHistory:
    def __init__(self, db):
        self.db=db
        db.executescript('''CREATE TABLE IF NOT EXISTS wait_history(
            session TEXT,robot TEXT,id TEXT,role TEXT,mode TEXT,start REAL,
            end REAL,elapsed REAL,status TEXT,reason TEXT,seen REAL,epoch TEXT,
            PRIMARY KEY(session,robot,id));
            CREATE INDEX IF NOT EXISTS wait_history_time ON wait_history(start);''')
        # Giữ bản ghi cũ, nhưng không gộp phép đo WAIT rộng trước đây vào dừng nhường.
        if 'definition' not in {r[1] for r in db.execute('PRAGMA table_info(wait_history)')}:
            db.execute("ALTER TABLE wait_history ADD COLUMN definition TEXT NOT NULL DEFAULT 'legacy'")
        db.execute("CREATE INDEX IF NOT EXISTS wait_history_definition_time ON wait_history(definition,start)")
        db.execute("CREATE TABLE IF NOT EXISTS wait_measurement(session TEXT,robot TEXT,definition TEXT,start REAL,end REAL,PRIMARY KEY(session,robot,definition))")
        db.execute("UPDATE wait_history SET status='interrupted',end=seen,reason='monitor_restarted' WHERE status='active'")

    def interrupt(self,session,robot,reason):
        self.db.execute("UPDATE wait_history SET status='interrupted',end=seen,reason=? WHERE session=? AND robot=? AND status='active'",(reason,session,robot))

    def ingest(self,frame):
        session,utc=frame['session'],frame['utc']
        for robot,row in frame['robots'].items():
            view=row.get('wait')
            if not (frame['fresh'] and row.get('fresh') and row.get('clock') and view and view.get('definition')==MEASUREMENT):
                self.interrupt(session,robot,'source_lost');continue
            self.db.execute("INSERT INTO wait_measurement VALUES(?,?,?,?,?) ON CONFLICT(session,robot,definition) DO UPDATE SET start=MIN(start,excluded.start),end=MAX(end,excluded.end)",(session,robot,MEASUREMENT,utc,utc))
            epoch=view.get('epoch','')
            self.db.execute("UPDATE wait_history SET status='interrupted',end=seen,reason='source_changed' WHERE session=? AND robot=? AND status='active' AND epoch<>?",(session,robot,epoch))
            for event in view.get('ended',[]):self.upsert(session,robot,row['role'],epoch,event,utc)
            current=view.get('current')
            if current:
                self.upsert(session,robot,row['role'],epoch,current,utc)
                self.db.execute("UPDATE wait_history SET status='interrupted',end=seen,reason='missing_transition' WHERE session=? AND robot=? AND status='active' AND id<>?",(session,robot,current['id']))
            else:self.interrupt(session,robot,'missing_transition')
        self.db.execute("UPDATE wait_history SET status='interrupted',end=seen,reason='session_changed' WHERE status='active' AND session<>?",(session,))

    def upsert(self,session,robot,role,epoch,event,utc):
        start,end=event['start_ms']/1000.,event.get('end_ms')
        end=None if end is None else end/1000.;elapsed=event['ms']/1000.
        if (event['status'] not in ('active','completed','interrupted') or
                not all(math.isfinite(v) and v>=0 for v in (start,elapsed)) or end is not None and end<start):return
        old=self.db.execute('SELECT status,reason FROM wait_history WHERE session=? AND robot=? AND id=?',(session,robot,event['id'])).fetchone()
        # Không mở lại/biến lượt đã mất chứng cứ thành lượt hoàn thành bình thường.
        if old and (old[0]=='completed' or old[0]=='interrupted'):
            return
        self.db.execute('''INSERT INTO wait_history(session,robot,id,role,mode,start,end,elapsed,status,reason,seen,epoch,definition) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?)
            ON CONFLICT(session,robot,id) DO UPDATE SET end=excluded.end,
            elapsed=excluded.elapsed,status=excluded.status,reason=excluded.reason,seen=excluded.seen''',
            (session,robot,event['id'],role,event['mode'],start,end,elapsed,event['status'],event['reason'],utc,epoch,MEASUREMENT))

    def rows(self,session,scope,start,end,robot='all',status='all',role='all',limited=True):
        sql='SELECT session,robot,id,role,mode,start,end,elapsed,status,reason,seen FROM wait_history WHERE definition=? AND start<? AND COALESCE(end,seen)>?'
        args=[MEASUREMENT,end,start]
        for column,value in [('session',session if scope=='session' else 'all'),('robot',robot),('role',role)]:
            if value!='all':sql+=' AND '+column+'=?';args.append(value)
        sql+=' ORDER BY start DESC,robot,id'
        found=self.db.execute(sql,args);rows=[]
        for sess,key,ident,assigned,mode,began,ended,elapsed,state,reason,seen in found:
            stop=min(end,ended if ended is not None else seen)
            clipped=max(0.,min(elapsed,stop-max(start,began)))
            # Báo cáo quá khứ phải phản ánh trạng thái tại mốc kết thúc bộ lọc.
            # Một lượt kết thúc sau mốc này vẫn đang WAIT ở thời điểm đang xem.
            if ended is not None and ended>end:
                ended,state,reason=None,'active','WAIT'
            if status!='all' and state!=status:continue
            rows.append(dict(id=ident,session=sess,robot=key,role=assigned,mode=mode,
                start_ms=int(began*1000),end_ms=None if ended is None else int(ended*1000),
                ms=round(clipped*1000),status=state,reason=reason))
            if limited and len(rows)>10000:raise ValueError('wait_history_range_too_large')
        return rows

    def covered(self,session,scope,start,end):
        # Không hiển thị số 0 giả cho những khoảng chỉ có dữ liệu kiểu cũ.
        sql='SELECT robot FROM wait_measurement WHERE definition=? AND start<=? AND end>=?'
        args=[MEASUREMENT,end,start]
        if scope=='session':sql+=' AND session=?';args.append(session)
        return {r[0] for r in self.db.execute(sql,args)}

    def summary(self,session,scope,start,end,role='all'):
        result={}
        for e in self.rows(session,scope,start,end,role=role,limited=False):
            a=result.setdefault(e['robot'],[0,0.,0.,0.,0]);seconds=e['ms']/1000.
            if e['status']=='completed':a[0]+=1;a[1]+=seconds;a[2]=max(a[2],seconds)
            elif e['status']=='active':a[3]+=seconds
            else:a[4]+=1
        return {k:[a[0],round(a[1],3),round(a[2],3),round(a[3],3),a[4]] for k,a in result.items()}
