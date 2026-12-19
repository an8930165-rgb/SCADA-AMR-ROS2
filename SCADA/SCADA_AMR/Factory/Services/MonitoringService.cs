// 19 · Trend và cảnh báo
// Lưu bộ đệm dữ liệu vẽ trend và phát cảnh báo khi trạng thái thay đổi. Cảnh báo không tự thay thế cơ chế an toàn ở ROS.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using SCADA_AMR.Networking;
using SCADA_AMR.Models;

namespace SCADA_AMR.Services
{
    #region RobotTrendSample · dữ liệu hoặc chức năng chuyên biệt
    public sealed class RobotTrendSample
    {
        public double At {get; internal set;}
        public string Epoch {get; internal set;}
        public double? Linear {get; internal set;}
        public double? Angular {get; internal set;}
        public double? Battery {get; internal set;}
    }
    #endregion

    #region RobotTrendHistory · dữ liệu hoặc chức năng chuyên biệt
    // Luồng UDP thêm mẫu trong khóa ngắn; UI đọc bản sao rồi vẽ ngoài khóa.
    // Vận tốc/ngắn hạn: tối đa 650 mẫu (~10 phút ở 1 Hz). Pin dài hạn: tối đa 4.400 mẫu (~12 giờ ở chu kỳ 10 giây).
    public sealed class RobotTrendHistory
    {
        public const int CapacityPerRobot=650;
        public const int BatteryCapacityPerRobot=4400;
        public const double BatterySampleIntervalSeconds=10.0;
        private readonly object gate=new object();
        private readonly Dictionary<string,Queue<RobotTrendSample>> data=new Dictionary<string,Queue<RobotTrendSample>>();
        private readonly Dictionary<string,Queue<RobotTrendSample>> batteryData=new Dictionary<string,Queue<RobotTrendSample>>();
        private readonly Dictionary<string,RobotTrendSample> lastBattery=new Dictionary<string,RobotTrendSample>();
        private readonly Dictionary<string,string> lastKeys=new Dictionary<string,string>();
        public static double Now {get{return (double)Stopwatch.GetTimestamp()/Stopwatch.Frequency;}}
        public void Add(string robot,TelemetrySnapshot snapshot)
        {
            if(snapshot==null || snapshot.Packet==null || !snapshot.IsFresh)return;
            var p=snapshot.Packet;
            string epoch=snapshot.SessionId+":"+p.BridgeId, key=epoch+":"+p.Sequence;
            bool velocity=Fresh(snapshot,p.Velocity.State,p.Velocity.AgeMilliseconds);
            var sample=new RobotTrendSample{At=Now,Epoch=epoch,Linear=velocity ? p.Velocity.Linear : null,
                Angular=velocity ? p.Velocity.Angular : null,Battery=p.Battery!=null && p.Battery.State=="fresh" ? p.Battery.Percent : null};
            lock(gate)
            {
                string previous;if(lastKeys.TryGetValue(robot,out previous) && previous==key)return;
                Queue<RobotTrendSample> queue;if(!data.TryGetValue(robot,out queue))data[robot]=queue=new Queue<RobotTrendSample>();
                lastKeys[robot]=key;queue.Enqueue(sample);while(queue.Count>CapacityPerRobot)queue.Dequeue();
                AddBatterySampleLocked(robot,sample);
            }
        }
        private void AddBatterySampleLocked(string robot,RobotTrendSample sample)
        {
            RobotTrendSample prev;
            bool hasPrev=lastBattery.TryGetValue(robot,out prev);
            bool shouldRecord=!hasPrev
                || prev.Epoch!=sample.Epoch
                || prev.Battery.HasValue!=sample.Battery.HasValue
                || sample.At-prev.At>=BatterySampleIntervalSeconds;
            if(!shouldRecord)return;
            Queue<RobotTrendSample> bq;
            if(!batteryData.TryGetValue(robot,out bq))batteryData[robot]=bq=new Queue<RobotTrendSample>();
            bq.Enqueue(sample);
            while(bq.Count>BatteryCapacityPerRobot)bq.Dequeue();
            lastBattery[robot]=sample;
        }
        private static bool Fresh(TelemetrySnapshot s,string state,long? age)
        {return state=="fresh" && age.HasValue && age+s.AgeMilliseconds<=UdpTestClient.ResponseTimeoutMilliseconds;}
        // Ngắt kết nối chủ động bắt đầu lại phần đồ thị trực tiếp; không xóa nhật ký nghiệp vụ.
        public void Clear() { lock(gate) { data.Clear(); batteryData.Clear(); lastBattery.Clear(); lastKeys.Clear(); } }
        public Dictionary<string,RobotTrendSample[]> Snapshot()
        {lock(gate){var result=new Dictionary<string,RobotTrendSample[]>();foreach(var pair in data)result[pair.Key]=pair.Value.ToArray();return result;}}
        public Dictionary<string,RobotTrendSample[]> BatterySnapshot()
        {lock(gate){var result=new Dictionary<string,RobotTrendSample[]>();foreach(var pair in batteryData)result[pair.Key]=pair.Value.ToArray();return result;}}
    }
    #endregion

    #region RobotAlert · dữ liệu hoặc chức năng chuyên biệt
    public sealed class RobotAlert
    {
        public string Level,Message;
    }
    #endregion

    #region RobotAlertTracker · dữ liệu hoặc chức năng chuyên biệt
    public sealed class RobotAlertTracker
    {
        sealed class Watch {public string Bridge,Goal,WaitId;public double? StillAt,X,Y;}
        readonly Dictionary<string,Watch> watches=new Dictionary<string,Watch>();
        readonly Dictionary<string,bool> alarms=new Dictionary<string,bool>();
        readonly Dictionary<string,string> states=new Dictionary<string,string>();
        void Alarm(List<RobotAlert> rows,string robot,string key,bool active,string raised,string cleared,string level="WARN")
        {
            key=robot+":"+key;bool previous;alarms.TryGetValue(key,out previous);alarms[key]=active;
            if(active!=previous)rows.Add(new RobotAlert{Level=active ? level : "INFO",Message=robot+" · "+(active ? raised : cleared)});
        }
        void State(List<RobotAlert> rows,string robot,string key,string value,string message,string level,bool normal=false)
        {
            key=robot+":"+key;string previous;bool known=states.TryGetValue(key,out previous);states[key]=value;
            if(previous!=value && (!normal || known))rows.Add(new RobotAlert{Level=level,Message=robot+" · "+message});
        }
        public RobotAlert[] Observe(string robot,TelemetryPacket packet,bool fresh,ControlSnapshot control,OperatorControlState op,double now)
        {
            var rows=new List<RobotAlert>();Watch w;if(!watches.TryGetValue(robot,out w))watches[robot]=w=new Watch();
            Alarm(rows,robot,"data",!fresh || packet==null,"Không nhận được dữ liệu mới","Đã nhận lại dữ liệu mới");
            if(!fresh || packet==null){w.StillAt=null;return rows.ToArray();}
            if(w.Bridge!=packet.BridgeId){w.Bridge=packet.BridgeId;w.Goal=null;w.StillAt=null;w.X=w.Y=null;}
            Alarm(rows,robot,"clock",packet.ClockState!="running","Thời gian mô phỏng không tiến","Thời gian mô phỏng đã tiến trở lại");
            if(packet.Navigation!=null)Alarm(rows,robot,"nav_ready",packet.Navigation.Ready==false,"Nav2 chưa sẵn sàng","Nav2 đã sẵn sàng trở lại");
            var battery=packet.Battery;
            if(battery!=null && battery.State=="fresh" && battery.Percent.HasValue)
            {
                string band=battery.Percent<=10 ? "critical" : battery.Percent<20 ? "low" : "normal";
                State(rows,robot,"battery",band,band=="normal" ? "Pin đã trở lại mức vận hành" :
                    String.Format("{0}: {1:0.0}%",band=="critical" ? "Pin rất thấp" : "Pin yếu",battery.Percent),band=="normal" ? "INFO" : "WARN",band=="normal");
                Alarm(rows,robot,"battery_fault",battery.Phase=="fault","Lỗi pin/sạc: "+battery.Reason,"Lỗi pin/sạc đã được giải quyết","ERROR");
            }
            bool valid=control!=null && control.IsFresh && control.BridgeId==packet.BridgeId;
            var traffic=valid ? control.Traffic : null;
            bool trafficFresh=traffic!=null && traffic.IsFresh && traffic.SourceFresh;
            // Một đồng hồ ROS: không gộp queued/blocked, không tự đếm 10 s tại UI.
            bool waiting=trafficFresh && traffic.WaitMode=="WAIT" && traffic.WaitId!=null;
            if(waiting && w.WaitId!=traffic.WaitId){alarms[robot+":traffic_wait"]=false;w.WaitId=traffic.WaitId;}
            if(trafficFresh || valid && control.Target==null){
                Alarm(rows,robot,"traffic_wait",waiting && traffic.WaitMilliseconds>=10000,
                    "WAIT kéo dài trên 10 giây"+(traffic==null||String.IsNullOrEmpty(traffic.BlockingRobot) ? "":" · đang nhường "+traffic.BlockingRobot),"Đã thoát cảnh báo WAIT kéo dài");
                Alarm(rows,robot,"planning_wait",trafficFresh&&traffic.HoldCause=="planning"&&traffic.HoldMilliseconds>=10000,
                    "Chờ lập đường/điều hướng trên 10 giây","Đã thoát trạng thái chờ lập đường/điều hướng kéo dài");
            }
            if(valid)Alarm(rows,robot,"motion_source",control.Target!=null&&traffic!=null&&traffic.IsFresh&&(!traffic.SourceFresh||traffic.HoldCause=="source"),
                "Dữ liệu pose/odom/clock chưa đủ mới để di chuyển","Dữ liệu di chuyển đã hợp lệ trở lại");
            bool active=valid && control.Target!=null && (control.State=="executing" || control.State=="accepted" || control.State=="canceling");
            string goal=active ? control.ActiveCommandId??control.Target.Label??control.GoalId : null;
            var pose=packet.Pose;bool measured=pose!=null && pose.State=="fresh" && pose.X.HasValue && pose.Y.HasValue && packet.ClockState=="running";
            if(!active || !measured){w.StillAt=null;w.X=w.Y=null;}
            else if(w.StillAt==null || w.Goal!=goal || !w.X.HasValue || Math.Sqrt(Math.Pow(pose.X.Value-w.X.Value,2)+Math.Pow(pose.Y.Value-w.Y.Value,2))>=.05)
            {w.StillAt=now;w.X=pose.X;w.Y=pose.Y;}
            w.Goal=goal;
            if(valid && measured)Alarm(rows,robot,"stuck",active && measured && w.StillAt.HasValue && now-w.StillAt.Value>=30,
                "Điều hướng không tiến triển vị trí trên 30 giây · cần kiểm tra kẹt","Đã thoát cảnh báo không tiến triển vị trí");
            if(valid)
            {
                bool fault=control.State=="aborted" || control.State=="rejected" || control.State=="unknown";
                string code=fault ? control.State+":"+control.GoalId+":"+control.Reason : "normal";
                State(rows,robot,"nav_fault",code,fault ? "Điều hướng cần xử lý: "+control.State+" · "+control.Reason : "Trạng thái điều hướng đã phục hồi",fault ? "WARN" : "INFO",!fault);
                if(trafficFresh)Alarm(rows,robot,"recovery_fault",traffic.State=="unknown" || (traffic.Reason??"").Contains("no_safe_recovery"),
                    "Phục hồi/điều phối cần xử lý: "+traffic.Reason,"Trạng thái phục hồi/điều phối đã ổn định");
            }
            if(op!=null && op.IsFresh && op.ControlMode=="manual" && op.Owner=="self")
            {
                bool blocked=op.Reason!=null && (op.Reason.StartsWith("manual_") && op.Reason!="manual_hold" || op.Reason=="outside_operating_area" || op.Reason.StartsWith("tf_"));
                State(rows,robot,"jog",blocked ? op.Reason : "normal",blocked ? "Điều khiển tay bị chặn: "+op.Reason : "Điều khiển tay đã sẵn sàng",blocked ? "WARN" : "INFO",!blocked);
            }
            return rows.ToArray();
        }
    }
    #endregion

}
