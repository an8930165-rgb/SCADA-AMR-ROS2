// 18 · Lưu lịch sử
// Lưu dữ liệu người vận hành, lịch sử Auto và nhật ký sự kiện nhiều phiên; giữ khóa nhận diện chống ghi trùng.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Runtime.Serialization;
using System.Threading.Tasks;
using SCADA_AMR.Models;
using System.Globalization;
using System.Text;

namespace SCADA_AMR.Services
{
    #region AutomaticTripRecord · dữ liệu hoặc chức năng chuyên biệt
    [DataContract]
    public sealed class AutomaticTripRecord
    {
        [DataMember] public string Session,Robot,Task,Source,Destination,State,Reason;
        [DataMember] public double? StartedSim,EndedSim;
        [DataMember] public DateTime ObservedUtc;
        [DataMember] public DateTime? StartedUtc,EndedUtc;
        [DataMember] public double? RealElapsedSeconds;
        public AutomaticTripRecord Copy(){return (AutomaticTripRecord)MemberwiseClone();}
    }
    #endregion

    #region AutomaticTripHistory · dữ liệu hoặc chức năng chuyên biệt
    public sealed class AutomaticTripHistory
    {
        readonly object gate=new object();readonly string path;
        readonly List<AutomaticTripRecord> records=new List<AutomaticTripRecord>();
        AutomaticTripRecord[] pending;Task worker=Task.CompletedTask;bool saving;
        public string Warning {get;private set;}
        public event Action<string> Error;
        public AutomaticTripHistory(string folder)
        {
            path=Path.Combine(folder,"automatic-trip-history.xml");
            try
            {
                if(File.Exists(path))using(var stream=File.OpenRead(path))
                {
                    if(stream.Length>8*1024*1024)throw new InvalidDataException("Lịch sử Auto quá lớn.");
                    var rows=(List<AutomaticTripRecord>)new DataContractSerializer(typeof(List<AutomaticTripRecord>)).ReadObject(stream);
                    if(rows==null || rows.Any(r=>r==null || String.IsNullOrEmpty(r.Session)||String.IsNullOrEmpty(r.Robot)||String.IsNullOrEmpty(r.Task)))throw new InvalidDataException("Lịch sử Auto không hợp lệ.");
                    records.AddRange(rows);
                }
            }
            catch(Exception e){Warning="Không đọc được lịch sử Auto; giữ nguyên file gốc: "+e.Message;}
        }
        public AutomaticTripRecord[] GetTrips(string robot)
        {lock(gate)return records.Where(r=>robot==null || r.Robot==robot).OrderByDescending(r=>r.ObservedUtc).Select(r=>r.Copy()).ToArray();}
        AutomaticTripRecord Get(string session,string robot,string task)
        {
            var r=records.FirstOrDefault(x=>x.Session==session && x.Robot==robot && x.Task==task);
            if(r==null){r=new AutomaticTripRecord{Session=session,Robot=robot,Task=task,State="executing",ObservedUtc=DateTime.UtcNow};records.Add(r);}
            return r;
        }
        static void Source(AutomaticTripRecord r,string location)
        {
            int n;if(location!=null && location.StartsWith("OUT_") && Int32.TryParse(location.Substring(4),out n) && n>=1 && n<8)
            {r.Source=location;r.Destination="IN_"+(n+1).ToString("00");}
        }
        static string Key(AutomaticTripRecord r){return String.Join("|",r.Source,r.Destination,r.State,r.Reason,r.StartedSim,r.EndedSim,r.StartedUtc,r.EndedUtc,r.RealElapsedSeconds);}
        public bool Observe(string session,FactoryRobot[] robots,IEnumerable<WarehouseEvent> events)
        {
            if(String.IsNullOrEmpty(session))return false;
            lock(gate)
            {
                string before=String.Join(";",records.Select(r=>r.Session+":"+r.Robot+":"+r.Task+":"+Key(r)));
                foreach(var e in (events??Enumerable.Empty<WarehouseEvent>()).OrderBy(e=>e.Sequence))
                {
                    if(String.IsNullOrEmpty(e.TaskId)||String.IsNullOrEmpty(e.RobotId) || !(e.Kind=="assigned" || e.Kind=="pickup" || e.Kind=="delivery"))continue;
                    var r=Get(session,e.RobotId,e.TaskId);
                    if(e.Kind=="assigned"){r.StartedSim=r.StartedSim.HasValue ? Math.Min(r.StartedSim.Value,e.SimulationTime) : e.SimulationTime;Source(r,e.Location);}
                    if(e.Kind=="assigned" && e.UtcTime.HasValue && !r.StartedUtc.HasValue)r.StartedUtc=e.UtcTime;
                    if(e.StartedUtc.HasValue && !r.StartedUtc.HasValue)r.StartedUtc=e.StartedUtc;
                    if(e.Kind=="pickup")Source(r,e.Location);
                    if(e.Kind=="delivery")
                    {r.Destination=e.Location;int n;if(r.Source==null && e.Location!=null && e.Location.StartsWith("IN_") && Int32.TryParse(e.Location.Substring(3),out n) && n>1)r.Source="OUT_"+(n-1).ToString("00");r.EndedSim=e.SimulationTime;r.State="succeeded";r.Reason=null;
                     if(e.UtcTime.HasValue)r.EndedUtc=e.UtcTime;
                     if(e.RealElapsedSeconds.HasValue)r.RealElapsedSeconds=e.RealElapsedSeconds;}
                }
                foreach(var robot in robots??new FactoryRobot[0])
                {
                    foreach(var old in records.Where(r=>r.Robot==robot.RobotId && !r.EndedSim.HasValue && (r.Session!=session || r.Task!=robot.TaskId)))
                    {old.State="unknown";old.Reason="Chưa nhận đủ kết quả từ ROS";}
                    if(String.IsNullOrEmpty(robot.TaskId))continue;
                    var current=Get(session,robot.RobotId,robot.TaskId);
                    if(!current.StartedUtc.HasValue && robot.AssignedUtc.HasValue)current.StartedUtc=robot.AssignedUtc;
                    current.Source=robot.Source??current.Source;current.Destination=robot.Destination??current.Destination;
                    if(current.EndedSim.HasValue)continue; // Snapshot trễ không được đảo giao hàng thành công.
                    current.State=robot.Phase=="fault" ? "fault" : robot.ControlMode=="manual" || robot.ControlMode=="taking_over" || robot.Phase=="operator_hold" ? "paused" : "executing";
                    current.Reason=robot.Reason;
                }
                string after=String.Join(";",records.Select(r=>r.Session+":"+r.Robot+":"+r.Task+":"+Key(r)));
                if(before==after)return false;
                while(records.Count>2000)
                {var old=records.Where(r=>r.EndedSim.HasValue).OrderBy(r=>r.ObservedUtc).FirstOrDefault();if(old==null)break;records.Remove(old);}
                if(Warning==null){pending=records.Select(r=>r.Copy()).ToArray();if(!saving){saving=true;worker=Task.Run((Action)SaveLoop);}}
                return true;
            }
        }
        void SaveLoop()
        {
            while(true)
            {
                AutomaticTripRecord[] rows;
                lock(gate){rows=pending;pending=null;if(rows==null){saving=false;return;}}
                string temp=path+".tmp";
                try
                {
                    Directory.CreateDirectory(Path.GetDirectoryName(path));
                    using(var file=new FileStream(temp,FileMode.Create,FileAccess.Write,FileShare.None))new DataContractSerializer(typeof(List<AutomaticTripRecord>)).WriteObject(file,rows.ToList());
                    if(File.Exists(path))File.Replace(temp,path,path+".bak");else File.Move(temp,path);
                }
                catch(Exception e){var error=Error;if(error!=null)error("Không lưu được lịch sử Auto: "+e.Message);}
            }
        }
        public Task FlushCompletion {get{lock(gate)return worker;}}
    }
    #endregion

    #region Nhật ký sự kiện bền vững · độc lập với lịch sử chuyến và kết nối ROS
    [DataContract]
    public sealed class EventHistoryRecord
    {
        [DataMember] public int Version=1;
        [DataMember] public string Id,SessionId,RosSessionId,Robot,Level,Group,Message;
        [DataMember] public DateTime UtcTime;
        // Lưu UTC trên đĩa; màn hình và Excel hiển thị giờ địa phương của máy Windows.
        public DateTime Time {get{return UtcTime.ToLocalTime();}set{UtcTime=value.ToUniversalTime();}}
        public EventHistoryRecord Copy(){return (EventHistoryRecord)MemberwiseClone();}
    }
    public sealed class EventHistoryStore
    {
        readonly object gate=new object();readonly List<EventHistoryRecord> pending=new List<EventHistoryRecord>();
        readonly string path;Task worker=Task.CompletedTask;bool saving;DateTime retryAfter;
        string readWarning,writeWarning;
        public string DirectoryPath {get;private set;}
        public string SessionId {get;private set;}
        public event Action<string> Error;
        public string Warning {get{lock(gate)return String.Join(" · ",new[]{readWarning,writeWarning}.Where(s=>!String.IsNullOrEmpty(s)));}}
        public int PendingCount {get{lock(gate)return pending.Count;}}
        public EventHistoryStore(string operatorFolder,string sessionId=null)
        {
            SessionId=sessionId??Guid.NewGuid().ToString("N");Guid id;
            if(!Guid.TryParseExact(SessionId,"N",out id))throw new ArgumentException("Mã phiên nhật ký không hợp lệ.");
            DirectoryPath=Path.Combine(operatorFolder,"event-history");
            // Mỗi lần mở SCADA tạo một file riêng: không ghi đè phiên cũ, hai cửa sổ không tranh cùng file.
            path=Path.Combine(DirectoryPath,DateTime.UtcNow.ToString("yyyyMMdd",CultureInfo.InvariantCulture)+"_"+SessionId+".jsonl");
        }
        static bool Valid(EventHistoryRecord row)
        {
            Guid id,session;return row!=null && row.Version==1 && Guid.TryParseExact(row.Id,"N",out id) && Guid.TryParseExact(row.SessionId,"N",out session)
                && row.UtcTime.Year>=2000 && !String.IsNullOrEmpty(row.Robot) && !String.IsNullOrEmpty(row.Level) && row.Group!=null && row.Message!=null;
        }
        public EventHistoryRecord[] ReadAll()
        {
            // Một dòng JSON là một sự kiện. Dòng bị cắt do mất điện không làm mất các dòng khác.
            // Chỉ đọc, không tự xóa/sửa file lỗi. Id loại bản ghi lặp nếu phải ghi lại sau lỗi ổ đĩa.
            var rows=new Dictionary<string,EventHistoryRecord>();int bad=0;string failure=null;
            var serializer=new System.Runtime.Serialization.Json.DataContractJsonSerializer(typeof(EventHistoryRecord));
            try{
                if(Directory.Exists(DirectoryPath))foreach(string file in Directory.GetFiles(DirectoryPath,"*.jsonl").OrderBy(f=>f,StringComparer.Ordinal)){
                    try{
                        using(var stream=new FileStream(file,FileMode.Open,FileAccess.Read,FileShare.ReadWrite))
                        using(var reader=new StreamReader(stream,Encoding.UTF8)){
                            string line;while((line=reader.ReadLine())!=null){
                                if(String.IsNullOrWhiteSpace(line))continue;
                                try{
                                    using(var memory=new MemoryStream(Encoding.UTF8.GetBytes(line))){
                                        var row=(EventHistoryRecord)serializer.ReadObject(memory);
                                        if(!Valid(row))throw new InvalidDataException("Bản ghi nhật ký không hợp lệ.");
                                        row.UtcTime=row.UtcTime.ToUniversalTime();if(!rows.ContainsKey(row.Id))rows.Add(row.Id,row);
                                    }
                                }catch{bad++;}
                            }
                        }
                    }catch(Exception e){failure=e.Message;}
                }
            }catch(Exception e){failure=e.Message;}
            lock(gate)readWarning=bad>0 || failure!=null ? "Nhật ký có "+bad+" dòng chưa đọc được; giữ nguyên file gốc"+(failure==null ? "." : ": "+failure) : null;
            return rows.Values.OrderBy(r=>r.UtcTime).ThenBy(r=>r.Id,StringComparer.Ordinal).ToArray();
        }
        public void Append(EventHistoryRecord record)
        {
            var row=record.Copy();if(String.IsNullOrEmpty(row.Id))row.Id=Guid.NewGuid().ToString("N");if(String.IsNullOrEmpty(row.SessionId))row.SessionId=SessionId;
            row.UtcTime=row.UtcTime.ToUniversalTime();if(!Valid(row))throw new ArgumentException("Sự kiện cần đủ thời gian, phiên và nội dung.");
            lock(gate){pending.Add(row);StartWriter(false);}
        }
        void StartWriter(bool force)
        {
            if(saving || pending.Count==0 || !force && DateTime.UtcNow<retryAfter)return;
            saving=true;
            // Gom một đợt ngắn rồi ghi ở luồng nền; không chặn luồng vẽ map/nhận dữ liệu SCADA.
            worker=Task.Run(async()=>{await Task.Delay(40).ConfigureAwait(false);SaveLoop();});
        }
        void SaveLoop()
        {
            var serializer=new System.Runtime.Serialization.Json.DataContractJsonSerializer(typeof(EventHistoryRecord));
            while(true){
                EventHistoryRecord[] batch;
                lock(gate){if(pending.Count==0){saving=false;return;}batch=pending.ToArray();pending.Clear();}
                try{
                    Directory.CreateDirectory(DirectoryPath);
                    using(var stream=new FileStream(path,FileMode.Append,FileAccess.Write,FileShare.Read)){
                        using(var writer=new StreamWriter(stream,new UTF8Encoding(false),4096,true)){
                            writer.WriteLine(); // Tách khỏi một đuôi ghi dở; dữ liệu cũ không bị ghi đè.
                            foreach(var row in batch)using(var memory=new MemoryStream()){
                                serializer.WriteObject(memory,row);writer.WriteLine(Encoding.UTF8.GetString(memory.ToArray()));
                            }
                            writer.Flush();stream.Flush(true);
                        }
                    }
                    lock(gate){writeWarning=null;retryAfter=default(DateTime);}
                }catch(Exception e){
                    string message="Không lưu được nhật ký sự kiện: "+e.Message;bool changed;
                    // Giữ hàng đợi để lần ghi/flush sau thử lại; không âm thầm bỏ cảnh báo khi ổ đĩa lỗi.
                    lock(gate){pending.InsertRange(0,batch);saving=false;retryAfter=DateTime.UtcNow.AddSeconds(2);changed=writeWarning!=message;writeWarning=message;}
                    var error=Error;if(changed && error!=null)error(message);return;
                }
            }
        }
        // Khi đóng form phải chờ batch cuối. Nếu vừa lỗi, thử lại một lần thay vì bỏ hàng đợi.
        public Task FlushCompletion {get{lock(gate){StartWriter(true);return worker;}}}
    }
    #endregion

    #region OperatorStore · dữ liệu hoặc chức năng chuyên biệt
    /// <summary>Small local operator store. Atomic replacement retains a previous backup; corrupt input is never overwritten.</summary>
    // Dịch vụ lưu điểm đích và lịch sử trên máy Windows, độc lập với ROS và đường truyền UDP.
    // client-id.txt giữ danh tính SCADA; operator-data.xml giữ dữ liệu; .bak giữ bản trước khi ghi đè.
    public sealed class OperatorStore
    {
        private readonly object gate = new object();
        private OperatorData data = new OperatorData();
        private readonly string dataPath;
        public string ClientId { get; private set; }
        public string DirectoryPath { get; private set; }
        public string Warning { get; private set; }
        public bool CanWrite { get; private set; }
        // Mặc định dùng LocalApplicationData của người dùng, không ghi dữ liệu vận hành vào thư mục source.
        public OperatorStore(string directory = null)
        {
            DirectoryPath = directory ?? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "SCADA_AMR");
            dataPath = Path.Combine(DirectoryPath, "operator-data.xml");
            try
            {
                Directory.CreateDirectory(DirectoryPath);
                string identityPath = Path.Combine(DirectoryPath, "client-id.txt");
                if (File.Exists(identityPath))
                {
                    Guid identity;
                    string value = File.ReadAllText(identityPath).Trim();
                    if (!Guid.TryParseExact(value, "N", out identity)) throw new InvalidDataException("client-id.txt không hợp lệ; cần khôi phục ID cũ trước khi điều khiển.");
                    ClientId = identity.ToString("N");
                }
                else
                {
                    ClientId = Guid.NewGuid().ToString("N");
                    AtomicWrite(identityPath, stream => { byte[] text = Encoding.UTF8.GetBytes(ClientId); stream.Write(text, 0, text.Length); });
                }
            }
            catch (Exception error) { ClientId = null; Warning = "Không lưu/đọc được danh tính điều khiển: " + error.Message; return; }
            try
            {
                if (File.Exists(dataPath))
                {
                    if (new FileInfo(dataPath).Length > 8 * 1024 * 1024) throw new InvalidDataException("File dữ liệu vượt giới hạn 8 MB.");
                    using (var input = File.OpenRead(dataPath)) data = (OperatorData)new DataContractSerializer(typeof(OperatorData)).ReadObject(input);
                    Validate(data);
                }
                CanWrite = true;
            }
            catch (Exception error)
            {
                // Nếu XML hỏng, giữ nguyên file và khóa ghi; tránh thay dữ liệu người dùng bằng danh sách rỗng.
                // Preserve the corrupt primary and backup for manual recovery. Do not silently reset user records.
                data = new OperatorData(); CanWrite = false;
                Warning = "Không đọc được dữ liệu điểm đích/lịch sử. File gốc và .bak được giữ nguyên, khóa ghi dữ liệu: " + error.Message;
            }
        }
        // Kiểm tra định dạng/giới hạn trước khi sử dụng dữ liệu cũ; phát hiện thiếu ID và trùng điểm.
        private static void Validate(OperatorData value)
        {
            if (value == null || value.Version != 1 || value.Destinations == null || value.Trips == null || value.Destinations.Count > 500 || value.Trips.Count > 2000)
                throw new InvalidDataException("Phiên bản hoặc số lượng bản ghi không hợp lệ.");
            foreach (var entry in value.Destinations)
            {
                if (entry == null || String.IsNullOrWhiteSpace(entry.Id) || String.IsNullOrWhiteSpace(entry.RobotId) || String.IsNullOrWhiteSpace(entry.MapIdentity))
                    throw new InvalidDataException("Bản ghi điểm đích thiếu danh tính.");
                ValidateDestination(entry.Name, entry.X, entry.Y, entry.Yaw);
            }
            if (value.Destinations.Select(x => x.Id).Distinct(StringComparer.Ordinal).Count() != value.Destinations.Count)
                throw new InvalidDataException("Trùng ID điểm đích.");
            foreach (var trip in value.Trips)
                if (trip == null || String.IsNullOrEmpty(trip.CommandId) || String.IsNullOrEmpty(trip.RobotId) || trip.StartedUtc == default(DateTime))
                    throw new InvalidDataException("Bản ghi chuyến đi không hợp lệ.");
        }
        private static void ValidateDestination(string name, double x, double y, double yaw)
        {
            if (String.IsNullOrWhiteSpace(name) || Encoding.UTF8.GetByteCount(name.Trim()) > 64 || name.Any(Char.IsControl))
                throw new ArgumentException("Tên điểm đích cần 1–64 byte UTF-8 và không chứa ký tự điều khiển.");
            if (!Finite(x) || !Finite(y) || !Finite(yaw) || Math.Abs(x) > 10000 || Math.Abs(y) > 10000 || Math.Abs(yaw) > Math.PI + 0.00001)
                throw new ArgumentException("Tọa độ/hướng điểm đích không hợp lệ.");
        }
        private static bool Finite(double value) { return !Double.IsNaN(value) && !Double.IsInfinity(value); }
        // Điểm đích chỉ được dùng khi cùng robot_id và cùng nội dung bản đồ (MapIdentity).
        public NamedDestination[] GetDestinations(string robotId, string mapIdentity)
        {
            lock (gate) return data.Destinations.Where(x => x.RobotId == robotId && x.MapIdentity == mapIdentity).OrderBy(x => x.Name).ToArray();
        }
        public TripRecord[] GetTrips(string robotId)
        {
            lock (gate) return data.Trips.Where(x => robotId == null || x.RobotId == robotId).OrderByDescending(x => x.StartedUtc).ToArray();
        }
        // Bảng đội chỉ cần mã nhiệm vụ hiện tại; tra trực tiếp để khỏi sort/cấp phát toàn bộ lịch sử mỗi 100 ms.
        public string GetTaskId(string robotId, string bridgeId, string commandId)
        {
            if (commandId == null || bridgeId == null) return null;
            lock (gate)
            {
                var trip = data.Trips.FirstOrDefault(t => t.RobotId == robotId && t.BridgeId == bridgeId && t.CommandId == commandId);
                return trip == null ? null : trip.TaskId;
            }
        }
        // Thay bản ghi trong bộ nhớ rồi lưu; nếu ghi đĩa lỗi thì trả lại bản cũ để không báo lưu giả.
        public void SaveDestination(string id, string robotId, string mapIdentity, string name, MapPose pose)
        {
            if (pose == null || String.IsNullOrEmpty(mapIdentity) || String.IsNullOrEmpty(robotId)) throw new ArgumentException("Cần chọn robot, bản đồ và vị trí trước khi lưu.");
            ValidateDestination(name, pose.X, pose.Y, pose.Yaw);
            lock (gate)
            {
                RequireWritable();
                if (data.Destinations.Any(x => x.Id != id && x.RobotId == robotId && x.MapIdentity == mapIdentity && String.Equals(x.Name, name.Trim(), StringComparison.CurrentCultureIgnoreCase)))
                    throw new ArgumentException("Tên điểm đích đã tồn tại trên bản đồ này.");
                var old = data.Destinations.FirstOrDefault(x => x.Id == id && x.RobotId == robotId && x.MapIdentity == mapIdentity);
                if (id != null && old == null) throw new InvalidOperationException("Không tìm thấy điểm đích cần cập nhật.");
                if (old == null && data.Destinations.Count >= 500) throw new InvalidOperationException("Đã đạt giới hạn 500 điểm đích.");
                var item = new NamedDestination { Id = id ?? Guid.NewGuid().ToString("N"), RobotId = robotId, MapIdentity = mapIdentity, Name = name.Trim(), X = pose.X, Y = pose.Y, Yaw = pose.Yaw };
                if (old != null) data.Destinations.Remove(old); data.Destinations.Add(item);
                try { Persist(); }
                catch { data.Destinations.Remove(item); if (old != null) data.Destinations.Add(old); throw; }
            }
        }
        // Bản cũ tạo trạm sạc hướng -90°. Đổi một lần theo giá trị hiện có,
        // không sửa điểm khác/hướng người dùng đã tùy chỉnh hoặc góc của chuyến cũ.
        public int UpdateLegacyChargingHeadings()
        {
            lock (gate)
            {
                RequireWritable();
                var old = data.Destinations.Where(point =>
                    Enumerable.Range(1, 3).Any(i => String.Equals(point.Name, "Trạm sạc " + i,
                        StringComparison.OrdinalIgnoreCase)) && Math.Abs(point.Yaw + Math.PI / 2) < .0001)
                    .ToDictionary(point => point, point => point.Yaw);
                if (old.Count == 0) return 0;
                foreach (var point in old.Keys) point.Yaw = Math.PI / 2;
                try { Persist(); }
                catch { foreach (var point in old) point.Key.Yaw = point.Value; throw; }
                return old.Count;
            }
        }
        public void DeleteDestination(string id)
        {
            lock (gate)
            {
                RequireWritable(); var old = data.Destinations.FirstOrDefault(x => x.Id == id);
                if (old == null) return; data.Destinations.Remove(old);
                try { Persist(); } catch { data.Destinations.Add(old); throw; }
            }
        }
        // Upsert là thêm nếu chưa có, cập nhật nếu đã có; khóa ghép gồm CommandId + RobotId + BridgeId.
        // Chỉ lệnh navigate thành chuyến đi; EndedUtc chỉ có khi ROS báo trạng thái kết thúc.
        public bool UpsertTrip(ControlCommand command, string mapIdentity, string layoutId = null)
        {
            if (command == null || command.Kind != "navigate") return false;
            lock (gate)
            {
                var old = data.Trips.FirstOrDefault(x => x.CommandId == command.CommandId && x.RobotId == command.RobotId && x.BridgeId == command.BridgeId);
                if (old != null && old.State == command.State && old.Reason == command.Reason && old.GoalId == command.GoalId) return false;
                var item = new TripRecord { LayoutId = old == null ? layoutId : old.LayoutId ?? layoutId, TaskId = old != null && old.TaskId != null ? old.TaskId : "T" + Guid.NewGuid().ToString("N"), CommandId = command.CommandId, RobotId = command.RobotId, MapIdentity = old == null ? mapIdentity : old.MapIdentity,
                    BridgeId = command.BridgeId, GoalId = command.GoalId, Label = command.Target == null ? old == null ? null : old.Label : command.Target.Label,
                    X = command.Target == null ? old == null ? null : old.X : (double?)command.Target.X,
                    Y = command.Target == null ? old == null ? null : old.Y : (double?)command.Target.Y,
                    Yaw = command.Target == null ? old == null ? null : old.Yaw : (double?)command.Target.Yaw,
                    StartedUtc = old == null ? (command.CreatedUtc == default(DateTime) ? DateTime.UtcNow : command.CreatedUtc) : old.StartedUtc,
                    UpdatedUtc = DateTime.UtcNow, State = command.State, Reason = command.Reason,
                    EndedUtc = command.IsTerminal ? (DateTime?)((old == null ? null : old.EndedUtc) ?? DateTime.UtcNow) : null };
                if (old != null) data.Trips.Remove(old); data.Trips.Add(item);
                // Khi cần giảm lịch sử, chỉ bỏ chuyến đã kết thúc; chuyến chưa rõ kết quả cần đối chiếu lại.
                // Retain unresolved trips; only evict old terminal records when bounded retention is reached.
                while (data.Trips.Count > 2000)
                {
                    var removable = data.Trips.Where(x => x.EndedUtc.HasValue && !ReferenceEquals(x, item)).OrderBy(x => x.StartedUtc).FirstOrDefault();
                    if (removable == null) { data.Trips.Remove(item); if (old != null) data.Trips.Add(old); throw new InvalidOperationException("Lịch sử có quá nhiều chuyến chưa xác nhận; cần lưu trữ và xử lý trước."); }
                    data.Trips.Remove(removable);
                }
                // Keep the latest live record in memory if disk becomes unavailable, report the failure explicitly.
                RequireWritable(); Persist(); return true;
            }
        }
        public void ExportTrips(string path, string robotId)
        {
            var trips = GetTrips(robotId);
            using (var output = new StreamWriter(path, false, new UTF8Encoding(true)))
            {
                output.WriteLine("task_id,command_id,robot_id,map_identity,layout_id,bridge_id,goal_id,label,x_m,y_m,yaw_rad,started_utc,updated_utc,ended_utc,state,reason");
                foreach (var t in trips)
                    output.WriteLine(String.Join(",", new[] { t.TaskId, t.CommandId, t.RobotId, t.MapIdentity, t.LayoutId, t.BridgeId, t.GoalId, t.Label,
                        Number(t.X), Number(t.Y), Number(t.Yaw), t.StartedUtc.ToString("O"), t.UpdatedUtc.ToString("O"),
                        t.EndedUtc.HasValue ? t.EndedUtc.Value.ToString("O") : "", t.State, t.Reason }.Select(Csv)));
            }
        }
        // Mất liên lạc chỉ đổi chuyến đang mở sang unknown, không gán succeeded/canceled theo suy đoán.
        public void MarkUnresolved(string reason, string robotId = null)
        {
            lock (gate)
            {
                bool changed = false;
                foreach (var trip in data.Trips.Where(t => !t.EndedUtc.HasValue && (robotId == null || t.RobotId == robotId)))
                {
                    if (trip.State == "unknown" && trip.Reason == reason) continue;
                    trip.State = "unknown"; trip.Reason = reason; trip.UpdatedUtc = DateTime.UtcNow; changed = true;
                }
                if (changed) { RequireWritable(); Persist(); }
            }
        }
        private static string Number(double? value) { return value.HasValue ? value.Value.ToString("R", CultureInfo.InvariantCulture) : ""; }
        private static string Csv(string value)
        {
            value = value ?? "";
            if (value.Length > 0 && "=+@".IndexOf(value[0]) >= 0) value = "'" + value;
            return "\"" + value.Replace("\"", "\"\"") + "\"";
        }
        private void RequireWritable()
        {
            if (!CanWrite) throw new IOException(Warning ?? "Kho dữ liệu điểm đích/lịch sử đang khóa ghi.");
        }
        private void Persist() { AtomicWrite(dataPath, stream => new DataContractSerializer(typeof(OperatorData)).WriteObject(stream, data)); }
        // Ghi trọn file tạm, flush xuống đĩa rồi đổi tên/thay file chính để tránh XML viết dở.
        // Nếu file chính đã có, File.Replace đồng thời giữ phiên bản trước trong file .bak.
        private static void AtomicWrite(string path, Action<FileStream> write)
        {
            string temporary = path + ".tmp-" + Guid.NewGuid().ToString("N");
            try
            {
                using (var stream = new FileStream(temporary, FileMode.CreateNew, FileAccess.Write, FileShare.None)) { write(stream); stream.Flush(true); }
                if (File.Exists(path)) File.Replace(temporary, path, path + ".bak", true);
                else File.Move(temporary, path);
            }
            finally { if (File.Exists(temporary)) File.Delete(temporary); }
        }
    }
    #endregion

}
