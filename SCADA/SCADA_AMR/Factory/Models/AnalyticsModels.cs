// Thống kê chỉ đọc: thứ tự mảng giống production/analytics.py phía ROS.
// Đọc model trước, sau đó AnalyticsWire để hiểu cách kiểm dữ liệu UDP.
using System;
using System.Linq;
using System.Runtime.Serialization;
using System.Xml.Linq;
namespace SCADA_AMR.Models
{
    public sealed class RobotAnalytics
    {
        public string RobotId,Role;
        // Làm việc, chờ giao thông, chờ trạm, rảnh, sạc, lỗi, thủ công, chưa xác định.
        public double[] Seconds=new double[8],Distance=new double[2];
        // Thành công, thất bại, hủy, phục hồi, can thiệp, số lượt chờ giao thông.
        public long[] Counts=new long[6];
        public double DurationSum,MaxWait;
        public bool WaitAvailable;public long WaitCount,WaitInterrupted;
        public double WaitTotal,WaitMaximum;public double? WaitCurrent;
        public double? WaitMean {get{return WaitCount==0 ? (double?)null:WaitTotal/WaitCount;}}
        public long DurationSamples;
        public double? P95;
        public double? Mean {get{return DurationSamples==0 ? (double?)null : DurationSum/DurationSamples;}}
        public double? SuccessRate {get{return Counts[0]+Counts[1]==0 ? (double?)null : 100.0*Counts[0]/(Counts[0]+Counts[1]);}}
        public double? UsefulPercent {get{double total=Seconds.Sum()-Seconds[6]-Seconds[7];return total<=0 ? (double?)null : 100.0*Seconds[0]/total;}}
    }
    public sealed class AnalyticsSnapshot
    {
        public string SessionId,SnapshotId;
        public DateTime FromUtc,ToUtc,GeneratedUtc;
        public int Queued;
        public bool QueueCurrent=true;
        public double OldestWait;
        public RobotAnalytics[] Robots=new RobotAnalytics[0];
        public double Hours {get{return Math.Max(0,(ToUtc-FromUtc).TotalHours);}}
        public double? Rate(RobotAnalytics robot){return Hours<=0 ? (double?)null : robot.Counts[0]/Hours;}
    }
    internal sealed class AnalyticsPage
    {
        internal AnalyticsSnapshot Snapshot;
        internal RobotAnalytics Row;
        internal int Offset,Total;
    }
    internal static class AnalyticsWire
    {
        static readonly DateTime Epoch=new DateTime(1970,1,1,0,0,0,DateTimeKind.Utc);
        static double Number(XElement root,string name)
        {double n=StrictJson.Number(root,name,false).Value;if(n<0)throw new SerializationException("Thống kê âm.");return n;}
        static double[] Numbers(XElement root,string name,int length)
        {
            var array=root.Element(name);if(array==null || (string)array.Attribute("type")!="array")throw new SerializationException("Thiếu mảng thống kê.");
            var a=array.Elements().ToArray();
            if(a.Length!=length)throw new SerializationException("Sai số cột thống kê.");
            return a.Select(e=>{double n; if((string)e.Attribute("type")!="number" || !Double.TryParse(e.Value,System.Globalization.NumberStyles.Float,System.Globalization.CultureInfo.InvariantCulture,out n) || Double.IsNaN(n)||Double.IsInfinity(n)||n<0||n>9007199254740991)throw new SerializationException("Số liệu thống kê không hợp lệ.");return n;}).ToArray();
        }
        internal static AnalyticsPage Parse(XElement root)
        {
            var s=new AnalyticsSnapshot{SessionId=StrictJson.String(root,"session_id"),SnapshotId=StrictJson.String(root,"snapshot_id"),
                FromUtc=Epoch.AddMilliseconds(Number(root,"from_ms")),ToUtc=Epoch.AddMilliseconds(Number(root,"to_ms")),GeneratedUtc=Epoch.AddMilliseconds(Number(root,"generated_ms")),
                Queued=(int)StrictJson.Integer(root,"queued",false),QueueCurrent=root.Element("queue_live")==null || StrictJson.Boolean(root,"queue_live")==true,OldestWait=Number(root,"oldest_wait_s")};
            StrictJson.HexId(s.SessionId,"session_id",false);StrictJson.HexId(s.SnapshotId,"snapshot_id",false);
            int offset=(int)StrictJson.Integer(root,"offset",false),total=(int)StrictJson.Integer(root,"total",false);
            if(total<0||total>32||offset<0||offset>=Math.Max(1,total)||s.ToUtc<s.FromUtc||s.GeneratedUtc<s.ToUtc||s.Queued<0||s.Queued>7||s.OldestWait>90*86400)throw new SerializationException("Trang thống kê không hợp lệ.");
            var p=new AnalyticsPage{Snapshot=s,Offset=offset,Total=total};
            if(total==0){if(root.Element("row")==null || (string)root.Element("row").Attribute("type")!="null")throw new SerializationException("Trang rỗng không hợp lệ.");return p;}
            var row=StrictJson.Field(root,"row","object");
            var counts=Numbers(row,"counts",6);var duration=Numbers(row,"duration",2);
            if(counts.Any(n=>n!=Math.Floor(n)||n>9007199254740991)||duration[1]!=Math.Floor(duration[1])||duration[1]>counts[0] || duration[0]>duration[1]*90*86400)throw new SerializationException("Bộ đếm thống kê không hợp lệ.");
            var r=new RobotAnalytics{RobotId=StrictJson.String(row,"robot"),Role=StrictJson.String(row,"role"),Seconds=Numbers(row,"seconds",8),Distance=Numbers(row,"distance",2),Counts=counts.Select(n=>(long)n).ToArray(),DurationSum=duration[0],DurationSamples=(long)duration[1],P95=StrictJson.Number(row,"p95"),MaxWait=Number(row,"max_wait")};
            if(!System.Text.RegularExpressions.Regex.IsMatch(r.RobotId,@"\A[A-Za-z_][A-Za-z0-9_]{0,63}\z") || !FactoryRoles.Codes.Contains(r.Role)||r.P95<0 || r.P95>90*86400 || r.MaxWait>90*86400 || r.Seconds.Any(n=>n>90*86400) || r.DurationSamples==0&&r.P95.HasValue || r.DurationSamples>0&&!r.P95.HasValue)throw new SerializationException("Robot thống kê không hợp lệ.");
            if(row.Element("wait")!=null){
                var a=row.Element("wait").Elements().ToArray();
                if(a.Length!=5||a.Any(e=>(string)e.Attribute("type")!="number"))throw new SerializationException("Sai bộ đếm WAIT.");
                double[] w;try{w=a.Select(e=>Double.Parse(e.Value,System.Globalization.CultureInfo.InvariantCulture)).ToArray();}catch{throw new SerializationException("Sai số WAIT.");}
                if(w.Any(n=>Double.IsNaN(n)||Double.IsInfinity(n)||n>9007199254740991)||w[0]<0||w[0]!=Math.Floor(w[0])||w[4]<0||w[4]!=Math.Floor(w[4])||w[1]<0||w[2]<0||w[3]<-1)throw new SerializationException("Bộ đếm WAIT không hợp lệ.");
                r.WaitAvailable=true;r.WaitCount=(long)w[0];r.WaitTotal=w[1];r.WaitMaximum=w[2];r.WaitCurrent=w[3]<0 ? (double?)null:w[3];r.WaitInterrupted=(long)w[4];
            }
            p.Row=r;return p;
        }
    }
    // Lượt WAIT do ROS lưu; UI không suy thời lượng từ tuổi gói UDP.
    public sealed class WaitRecord
    {
        public string Id,SessionId,RobotId,Role,Mode,Status,Reason;
        public DateTime StartUtc;public DateTime? EndUtc;public double Seconds;
    }
    public sealed class WaitHistorySnapshot
    {
        public string SessionId,SnapshotId;public DateTime FromUtc,ToUtc,GeneratedUtc;
        public int Total,Offset;public WaitRecord[] Rows=new WaitRecord[0];
    }
    internal sealed class WaitHistoryPage {internal WaitHistorySnapshot Snapshot;internal WaitRecord Row;}
    internal static class WaitHistoryWire
    {
        static readonly DateTime Epoch=new DateTime(1970,1,1,0,0,0,DateTimeKind.Utc);
        internal static WaitHistoryPage Parse(XElement root)
        {
            var s=new WaitHistorySnapshot{SessionId=StrictJson.String(root,"session_id"),SnapshotId=StrictJson.String(root,"snapshot_id"),
                FromUtc=Epoch.AddMilliseconds(StrictJson.Number(root,"from_ms",false).Value),ToUtc=Epoch.AddMilliseconds(StrictJson.Number(root,"to_ms",false).Value),
                GeneratedUtc=Epoch.AddMilliseconds(StrictJson.Number(root,"generated_ms",false).Value),Offset=(int)StrictJson.Integer(root,"offset",false),Total=(int)StrictJson.Integer(root,"total",false)};
            StrictJson.HexId(s.SessionId,"session_id",false);StrictJson.HexId(s.SnapshotId,"snapshot_id",false);
            if(s.Total<0||s.Total>10000||s.Offset<0||s.Offset>=Math.Max(1,s.Total)||s.ToUtc<s.FromUtc||s.GeneratedUtc<s.ToUtc)throw new SerializationException("Trang WAIT không hợp lệ.");
            var p=new WaitHistoryPage{Snapshot=s};
            if(s.Total==0){if(root.Element("row")==null||(string)root.Element("row").Attribute("type")!="null")throw new SerializationException("Trang WAIT rỗng sai.");return p;}
            var r=StrictJson.Field(root,"row","object");var ended=StrictJson.Number(r,"end_ms");
            p.Row=new WaitRecord{Id=StrictJson.String(r,"id"),SessionId=StrictJson.String(r,"session"),RobotId=StrictJson.String(r,"robot"),Role=StrictJson.String(r,"role"),
                Mode=StrictJson.String(r,"mode"),Status=StrictJson.String(r,"status"),Reason=StrictJson.String(r,"reason"),
                StartUtc=Epoch.AddMilliseconds(StrictJson.Number(r,"start_ms",false).Value),EndUtc=ended.HasValue ? (DateTime?)Epoch.AddMilliseconds(ended.Value):null,
                Seconds=StrictJson.Number(r,"ms",false).Value/1000.0};
            StrictJson.HexId(p.Row.Id,"id",false);StrictJson.HexId(p.Row.SessionId,"session",false);
            StrictJson.Enum(p.Row.Status,"active","completed","interrupted");StrictJson.Enum(p.Row.Mode,"auto","manual");
            if(!System.Text.RegularExpressions.Regex.IsMatch(p.Row.RobotId,@"\A[A-Za-z_][A-Za-z0-9_]{0,63}\z")||!FactoryRoles.Codes.Contains(p.Row.Role)||p.Row.Seconds<0||p.Row.Seconds>90*86400||p.Row.Reason.Length>128||p.Row.EndUtc<p.Row.StartUtc||(p.Row.Status=="active")==p.Row.EndUtc.HasValue)throw new SerializationException("Lượt WAIT không hợp lệ.");
            return p;
        }
    }

}
