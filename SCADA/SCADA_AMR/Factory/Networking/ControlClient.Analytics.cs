// Lấy báo cáo cả đội bằng một lượt phân trang mỗi 5 giây; không mở socket riêng.
// Mọi trang phải cùng snapshot, thời gian và phiên; lỗi giữa chừng không công bố bảng dở.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using SCADA_AMR.Models;
namespace SCADA_AMR.Networking
{
    public sealed partial class UdpControlClient
    {
        // Mỗi client chỉ tải một ảnh WAIT tại một thời điểm. Nếu xuất Excel trong
        // lúc UI đang tải, chờ lượt đó xong để không thay snapshot giữa các trang.
        private readonly System.Threading.SemaphoreSlim waitHistoryGate=new System.Threading.SemaphoreSlim(1,1);
        public async Task<WaitHistorySnapshot> GetWaitHistoryAsync(string scope,DateTime fromUtc,DateTime toUtc,string robot="all",string status="all",int page=0,bool exportAll=false,string role="all")
        {
            await waitHistoryGate.WaitAsync().ConfigureAwait(false);
            try{return await FetchWaitHistoryAsync(scope,fromUtc,toUtc,robot,status,page,exportAll,role).ConfigureAwait(false);}
            finally{waitHistoryGate.Release();}
        }
        // Tải 20 lượt cho trang UI; xuất Excel lấy hết cùng một snapshot bất biến.
        private async Task<WaitHistorySnapshot> FetchWaitHistoryAsync(string scope,DateTime fromUtc,DateTime toUtc,string robot="all",string status="all",int page=0,bool exportAll=false,string role="all")
        {
            if(role!="all"&&!FactoryRoles.Codes.Contains(role))throw new ArgumentException("Vai trò WAIT không hợp lệ.");
            if((scope!="session"&&scope!="period")||toUtc<=fromUtc||toUtc-fromUtc>TimeSpan.FromDays(31)||page<0||page>=500)throw new ArgumentException("Khoảng lịch sử WAIT không hợp lệ.");
            if(!System.Text.RegularExpressions.Regex.IsMatch(robot,@"\A[A-Za-z_][A-Za-z0-9_]{0,63}\z")||!new[]{"all","active","completed","interrupted"}.Contains(status))throw new ArgumentException("Bộ lọc WAIT không hợp lệ.");
            Session current;lock(gate){current=session;if(current==null||current.BridgeId==null)throw new InvalidOperationException("Chưa kết nối ROS.");}
            var epoch=new DateTime(1970,1,1,0,0,0,DateTimeKind.Utc);var rows=new List<WaitRecord>();WaitHistorySnapshot snapshot=null;
            int begin=exportAll ? 0:page*20,stop=begin+1;
            for(int offset=begin;offset<stop;offset++){
                var q=NewRequest(current,"get_wait_history");q.AnalyticsScope=scope;q.AnalyticsFrom=(long)(fromUtc.ToUniversalTime()-epoch).TotalMilliseconds;q.AnalyticsTo=(long)(toUtc.ToUniversalTime()-epoch).TotalMilliseconds;
                q.WarehouseRole=role;q.WaitRobot=robot;q.WaitStatus=status;q.Offset=offset;q.CorridorSnapshotId=snapshot==null ? null:snapshot.SnapshotId;
                var reply=await Exchange(current,q).ConfigureAwait(false);lock(gate){EnsureCurrent(current);EnsureEpoch(current,reply.BridgeId);}
                var p=reply.WaitHistory;if(p==null||p.Snapshot.Offset!=offset)throw new InvalidOperationException("Thiếu trang WAIT.");
                if(snapshot==null){snapshot=p.Snapshot;stop=Math.Min(snapshot.Total,exportAll ? 10000:begin+20);}
                else if(p.Snapshot.SnapshotId!=snapshot.SnapshotId||p.Snapshot.SessionId!=snapshot.SessionId||p.Snapshot.Total!=snapshot.Total||p.Snapshot.FromUtc!=snapshot.FromUtc||p.Snapshot.ToUtc!=snapshot.ToUtc||p.Snapshot.GeneratedUtc!=snapshot.GeneratedUtc)throw new InvalidOperationException("Ảnh lịch sử WAIT thay đổi.");
                if(p.Row!=null){if(rows.Any(r=>r.SessionId==p.Row.SessionId&&r.RobotId==p.Row.RobotId&&r.Id==p.Row.Id))throw new InvalidOperationException("Trùng lượt WAIT.");rows.Add(p.Row);}
            }
            snapshot.Rows=rows.ToArray();return snapshot;
        }
        public async Task<AnalyticsSnapshot> GetAnalyticsAsync(string scope,DateTime fromUtc,DateTime toUtc,string role="all")
        {
            var epoch=new DateTime(1970,1,1,0,0,0,DateTimeKind.Utc);
            if(scope!="session"&&scope!="period" || toUtc<=fromUtc || toUtc-fromUtc>TimeSpan.FromDays(31) || role!="all"&&!FactoryRoles.Codes.Contains(role))throw new ArgumentException("Khoảng thống kê tối đa 31 ngày.");
            Session current;lock(gate){current=session;if(current==null||current.BridgeId==null)throw new InvalidOperationException("Chưa kết nối ROS.");}
            var rows=new List<RobotAnalytics>();AnalyticsSnapshot result=null;int total=0;
            for(int offset=0;offset<Math.Max(1,total);offset++)
            {
                var q=NewRequest(current,"get_analytics");q.AnalyticsScope=scope;q.AnalyticsFrom=(long)(fromUtc.ToUniversalTime()-epoch).TotalMilliseconds;q.AnalyticsTo=(long)(toUtc.ToUniversalTime()-epoch).TotalMilliseconds;
                q.WarehouseRole=role;q.Offset=offset;q.CorridorSnapshotId=result==null ? null : result.SnapshotId;
                var reply=await Exchange(current,q).ConfigureAwait(false);
                lock(gate){EnsureCurrent(current);EnsureEpoch(current,reply.BridgeId);}
                var page=reply.Analytics;
                if(page==null||page.Offset!=offset)throw new InvalidOperationException("Thiếu trang thống kê.");
                if(result==null){result=page.Snapshot;total=page.Total;}
                else if(page.Total!=total||page.Snapshot.SnapshotId!=result.SnapshotId||page.Snapshot.SessionId!=result.SessionId||page.Snapshot.FromUtc!=result.FromUtc||page.Snapshot.ToUtc!=result.ToUtc||page.Snapshot.GeneratedUtc!=result.GeneratedUtc)throw new InvalidOperationException("Phiên thống kê đã thay đổi.");
                if(page.Row!=null){if(rows.Any(r=>r.RobotId==page.Row.RobotId))throw new InvalidOperationException("Trùng robot thống kê.");rows.Add(page.Row);}
            }
            result.Robots=rows.ToArray();return result;
        }
    }
}
