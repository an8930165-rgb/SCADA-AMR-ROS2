// 15 · Các lệnh vận hành
// Các partial của UdpControlClient: tiếp quản/jog/dừng khẩn và điều khiển sản xuất factory. Cùng sử dụng cơ chế gửi/xác nhận ở ControlClient.cs.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Diagnostics;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading.Tasks;
using SCADA_AMR.Models;
using System.Collections.Generic;

namespace SCADA_AMR.Networking
{
    public sealed partial class UdpControlClient
    {
        #region Khối A · Lệnh tiếp quản, jog và dừng/khôi phục toàn đội
        private sealed class ManualReplyWatch
        {
            public ControlRequest Request;
            public long At;
        }
        // Theo dõi ACK/lỗi riêng, không bắt nhịp giữ nút 100 ms chờ mạng.
        private bool HandleManualReply(Session current,ControlReply reply)
        {
            string rejected=null,drive=null;
            lock(gate)
            {
                if(!ReferenceEquals(session,current))return true;
                ManualReplyWatch watch;
                if(reply.RobotId!=current.RobotId || !current.ManualPending.TryGetValue(reply.RequestId,out watch))return false;
                if(reply.BridgeId!=current.BridgeId || !Matches(watch.Request,reply))return true;
                current.ManualPending.Remove(reply.RequestId);
                if(Milliseconds(watch.At)>=2000)return true;
                current.Received++;current.Rtt=Milliseconds(watch.At);
                if(reply.Type=="error" && current.ManualRejected.Add(watch.Request.DriveId))
                {
                    drive=watch.Request.DriveId;rejected=reply.Reason;
                    if(current.ManualRejected.Count>64)current.ManualRejected.Clear();
                }
            }
            if(rejected!=null)
            {
                var handler=Log;
                if(handler!=null)handler(this,new ControlLogEventArgs{Direction="MANUAL",Message=rejected,ManualDriveId=drive,SessionId=current.Id});
            }
            return true;
        }
        private OperatorControlState operatorState;
        private long operatorAt,operatorSession,highestDriveSequence;
        public OperatorControlState OperatorState
        {
            get { lock(gate) {
                if(operatorState==null || session==null || operatorSession!=session.Id)return null;
                var copy=operatorState.Copy();
                copy.IsFresh=Milliseconds(operatorAt)<2500 && copy.BridgeId==session.BridgeId;
                copy.ReceivedAtTicks=operatorAt;
                return copy;
            }}
        }
        private void StoreOperator(Session current,OperatorControlState state)
        {
            if(state==null)throw new InvalidOperationException("Thiếu trạng thái tiếp quản ROS.");
            lock(gate) {
                EnsureCurrent(current);
                if(operatorState!=null && operatorSession==current.Id &&
                    operatorState.BridgeId==state.BridgeId && state.Revision<operatorState.Revision)return;
                operatorState=state.Copy();operatorAt=Stopwatch.GetTimestamp();operatorSession=current.Id;
            }
        }
        public async Task<OperatorControlState> GetOperatorStateAsync()
        {
            Session current;
            lock(gate) {current=session;if(current==null || current.BridgeId==null)throw new InvalidOperationException("Chưa kết nối ROS.");}
            var reply=await Exchange(current,NewRequest(current,"get_operator_state")).ConfigureAwait(false);
            StoreOperator(current,reply.Operator);return OperatorState;
        }
        private long NextDriveSequence()
        {
            // Dùng mốc UTC để mở lại WinForms cùng client_id không quay seq về1.
            // Nhân1024 vẫn nằm dưới2^53; khóa gate giữ tăng chặt khi đồng hồ lùi.
            long clock=(DateTime.UtcNow.Ticks-621355968000000000L)/TimeSpan.TicksPerMillisecond*1024;
            highestDriveSequence=Math.Max(highestDriveSequence+1,clock);
            if(highestDriveSequence>9007199254740991L)throw new InvalidOperationException("Hết miền sequence điều khiển tay.");
            return highestDriveSequence;
        }
        public async Task SendManualDriveAsync(string driveId,double linear,double angular)
        {
            StrictJson.HexId(driveId,"drive_id",false);
            if(Double.IsNaN(linear)||Double.IsInfinity(linear)||Double.IsNaN(angular)||Double.IsInfinity(angular)||
                Math.Abs(linear)>.080001 || Math.Abs(angular)>.400001 || Math.Abs(linear)>0 && Math.Abs(angular)>0)
                throw new ArgumentException("Vận tốc thủ công ngoài giới hạn.");
            Session current;ControlRequest q;
            lock(gate) {
                current=session;var state=OperatorState;
                if(current==null || state==null || !state.IsFresh || !state.CanJog || state.Owner!="self" ||
                    !MakeSnapshot(current,true).IsFresh || current.LeaseId==null ||
                    Milliseconds(current.LeaseAt)>=current.LeaseMilliseconds-100)
                    throw new InvalidOperationException("Chưa có quyền giữ nút cho robot này.");
                q=NewRequest(current,"manual_drive");q.BridgeId=current.BridgeId;q.LeaseId=current.LeaseId;
                q.DriveId=driveId;q.DriveSequence=NextDriveSequence();q.ManualLinear=linear;q.ManualAngular=angular;
                foreach(string key in current.ManualPending.Where(x=>Milliseconds(x.Value.At)>=2000).Select(x=>x.Key).ToArray())current.ManualPending.Remove(key);
                if(current.ManualPending.Count>=32)current.ManualPending.Remove(current.ManualPending.OrderBy(x=>x.Value.At).First().Key);
                current.ManualPending[q.RequestId]=new ManualReplyWatch{Request=q,At=Stopwatch.GetTimestamp()};
            }
            // Không đợi ACK mỗi100ms, không chiếm MutationBusy hay hàng đợi truy vấn.
            var data=q.Serialize();await current.Socket.SendAsync(data,data.Length).ConfigureAwait(false);
        }
        public async Task StopManualDriveAsync(string driveId)
        {
            StrictJson.HexId(driveId,"drive_id",false);
            Session current;ControlRequest q;
            lock(gate) {
                current=session;if(current==null || current.BridgeId==null || current.LeaseId==null)return;
                q=NewRequest(current,"manual_stop");q.BridgeId=current.BridgeId;q.LeaseId=current.LeaseId;
                q.DriveId=driveId;q.DriveSequence=NextDriveSequence();
                // ACK lỗi đến sau nhả nút không được hủy một cử chỉ mới.
                foreach(string key in current.ManualPending.Where(x=>x.Value.Request.DriveId==driveId).Select(x=>x.Key).ToArray())current.ManualPending.Remove(key);
            }
            // Một STOP có cùng id/seq được lặp lại; gói tiến tới trễ không mở lại ID đã dừng.
            var data=q.Serialize();
            for(int attempt=0;attempt<3;attempt++) {
                try {await current.Socket.SendAsync(data,data.Length).ConfigureAwait(false);}
                catch(ObjectDisposedException){return;}catch(SocketException){if(attempt==2)return;}
                if(attempt<2)await Task.Delay(40).ConfigureAwait(false);
            }
        }
        // Dừng toàn đội dùng socket riêng để không chờ lease, MutationBusy hay hàng đợi bản đồ.
        private Task<ControlReply> PriorityExchange(Session current,ControlRequest request)
        {
            IPEndPoint endpoint;
            lock(gate){EnsureCurrent(current);endpoint=(IPEndPoint)current.Socket.Client.RemoteEndPoint;}
            var encoded=request.Serialize();
            return Task.Run(()=> {
                using(var urgent=new UdpClient(AddressFamily.InterNetwork)) {
                    urgent.Connect(endpoint);urgent.Client.ReceiveTimeout=150;
                    var deadline=Stopwatch.StartNew();
                    while(deadline.ElapsedMilliseconds<1500) {
                        current.Cancellation.Token.ThrowIfCancellationRequested();
                        urgent.Send(encoded,encoded.Length);
                        try {
                            IPEndPoint source=null;var reply=ControlWire.Parse(urgent.Receive(ref source));
                            if(reply.RobotId!=request.RobotId || reply.RequestId!=request.RequestId || !Matches(request,reply))continue;
                            if(reply.Type=="error")throw new InvalidOperationException(reply.Reason);
                            return reply;
                        } catch(SocketException e) {if(e.SocketErrorCode!=SocketError.TimedOut)throw;}
                    }
                    throw new TimeoutException("Chưa xác nhận yêu cầu dừng/nhả dừng toàn đội.");
                }
            });
        }
        public async Task<OperatorControlState> StopFleetAsync(string stopId=null)
        {
            Session current;ControlRequest q;
            lock(gate) {
                current=session;if(current==null)throw new InvalidOperationException("Chưa mở UDP để gửi dừng toàn đội.");
                q=NewRequest(current,"fleet_stop");q.StopId=stopId ?? Guid.NewGuid().ToString("N");
                StrictJson.HexId(q.StopId,"stop_id",false);
            }
            var reply=await PriorityExchange(current,q).ConfigureAwait(false);
            StoreOperator(current,reply.Operator);return OperatorState;
        }
        public async Task<ControlCommand> ResetFleetStopAsync(string stopId)
        {
            StrictJson.HexId(stopId,"stop_id",false);
            Session current;ControlRequest q;string bridge;
            lock(gate) {
                current=session;var op=OperatorState;
                if(current==null || op==null || !op.IsFresh || !op.EmergencyStop || !op.CanReset || op.StopId!=stopId ||
                    current.LeaseId==null || Milliseconds(current.LeaseAt)>=current.LeaseMilliseconds-250)
                    throw new InvalidOperationException("Chờ ROS xác nhận toàn đội dừng trước khi nhả dừng.");
                bridge=current.BridgeId;q=NewRequest(current,"fleet_reset");q.StopId=stopId;
                q.BridgeId=bridge;q.LeaseId=current.LeaseId;q.CommandId=Guid.NewGuid().ToString("N");
                q.CommandSequence=checked(++highestSequence);
            }
            var reply=await PriorityExchange(current,q).ConfigureAwait(false);
            lock(gate)EnsureEpoch(current,bridge);
            if(reply.Command==null || reply.Command.State=="rejected")throw new InvalidOperationException(reply.Command==null ? "Thiếu xác nhận nhả dừng." : reply.Command.Reason);
            return reply.Command;
        }
        #endregion

        #region Khối B · Lệnh phân công và lấy dữ liệu sản xuất factory
        public async Task<FactorySnapshot> GetFactoryAsync()
        {
            Session current; string bridge;
            lock (gate) { current = session; if (current == null || current.BridgeId == null) throw new InvalidOperationException("Chưa kết nối ROS."); bridge = current.BridgeId; }
            var first = (await Exchange(current, NewRequest(current, "get_factory_state")).ConfigureAwait(false)).Factory;
            if (first == null) throw new InvalidOperationException("Chưa có dữ liệu nhà máy.");
            var robots = new List<FactoryRobot>();
            for (int i = 0; i < first.RobotIds.Length; i++)
            {
                var q = NewRequest(current, "get_factory_robot"); q.SimulationSession = first.SessionId; q.SnapshotRevision = first.Revision; q.Offset = i;
                var row = (await Exchange(current, q).ConfigureAwait(false)).FactoryRobot;
                if (row == null || row.SessionId != first.SessionId || row.Revision != first.Revision || row.RobotId != first.RobotIds[i]) throw new InvalidOperationException("Phiên nhà máy thay đổi.");
                robots.Add(row);
            }
            // Kiểm tất cả trang đúng roster và cargo của cùng snapshot trước khi công bố.
            if(robots.Where((row,i)=>row.CargoStage!=first.Cargo[i]).Any())throw new InvalidOperationException("Dữ liệu hàng trên robot không khớp snapshot.");
            lock (gate) EnsureEpoch(current, bridge);
            first.Robots = robots.ToArray(); return first;
        }
        public async Task<WarehouseEvents> GetFactoryEventsAsync(string simulationSession, long cursor)
        {
            Session current; string bridge;
            lock (gate) { current = session; if (current == null) throw new InvalidOperationException("Chưa kết nối ROS."); bridge = current.BridgeId; }
            var q = NewRequest(current, "get_factory_events"); q.SimulationSession = simulationSession; q.EventCursor = cursor;
            var reply = await Exchange(current, q).ConfigureAwait(false);
            lock (gate) EnsureEpoch(current, bridge);
            if (reply.FactoryEvents == null || reply.FactoryEvents.SessionId != simulationSession) throw new InvalidOperationException("Phiên nhà máy thay đổi.");
            return reply.FactoryEvents;
        }
        public async Task<ControlCommand> FactoryControlAsync(string simulationSession, string action, string role = null, long? assignmentRevision = null)
        {
            if (action == "assign_role")
            {
                if (Array.IndexOf(FactoryRoles.Codes,role) < 0 || !assignmentRevision.HasValue || assignmentRevision < 0)
                    throw new ArgumentException("Thiếu vai trò hoặc phiên bản phân công hợp lệ.");
            }
            else if (role != null || assignmentRevision.HasValue) throw new ArgumentException("Vai trò chỉ gửi trong lệnh phân công.");
            Session current; ControlRequest q; string bridge;
            lock (gate)
            {
                current = session; var state = MakeSnapshot(current, current != null);
                if (current == null || !state.IsFresh || !state.LayoutMatches || current.LeaseId == null ||
                    Milliseconds(current.LeaseAt) >= current.LeaseMilliseconds - 250)
                    throw new InvalidOperationException("Chưa có quyền điều khiển nhà máy còn mới.");
                if (current.MutationBusy) throw new InvalidOperationException("Đang xác nhận lệnh trước.");
                current.MutationBusy = true;
                bridge = current.BridgeId; q = NewRequest(current, "factory_control");
                q.SimulationSession = simulationSession; q.Action = action;
                q.WarehouseRole = role; q.AssignmentRevision = assignmentRevision;
                q.BridgeId = bridge; q.LeaseId = current.LeaseId;
                q.CommandId = Guid.NewGuid().ToString("N"); q.CommandSequence = checked(++highestSequence);
            }
            // Retry giữ nguyên command_id/sequence/lease; backend chống thực hiện lặp.
            try
            {
            var encoded = q.Serialize(); Exception last = null;
            var confirmationClock = Stopwatch.StartNew();
            for (int attempt = 0; attempt < 3; attempt++)
            {
                try
                {
                    var reply = await Exchange(current, q, encoded).ConfigureAwait(false);
                    lock (gate) EnsureEpoch(current, bridge);
                    if (reply.Command == null) throw new InvalidOperationException("Thiếu kết quả điều khiển nhà máy.");
                    // accepted chỉ xác nhận đã nhận lệnh. Runtime tách process
                    // còn phải hoàn tất giao dịch; đối soát cùng ID, không tạo lệnh mới.
                    var command = reply.Command;
                    while (command.State != "succeeded" && command.State != "rejected" &&
                           command.State != "aborted" && command.State != "canceled")
                    {
                        if (confirmationClock.ElapsedMilliseconds >= 4500)
                            throw new TimeoutException("Chưa xác nhận kết quả lệnh nhà máy; đang giữ ID để đối soát.");
                        await Task.Delay(120).ConfigureAwait(false);
                        ControlRequest query;
                        lock (gate) { EnsureEpoch(current, bridge); query = NewRequest(current, "get_command"); query.CommandId = q.CommandId; }
                        var observed = await Exchange(current, query, query.Serialize()).ConfigureAwait(false);
                        lock (gate) EnsureEpoch(current, bridge);
                        if (observed.Command == null) throw new InvalidOperationException("Thiếu kết quả đối soát lệnh nhà máy.");
                        command = observed.Command;
                    }
                    if (command.State != "succeeded") throw new InvalidOperationException(command.Reason ?? command.State);
                    return command;
                }
                catch (TimeoutException e) { last = e; }
            }
            throw new TimeoutException("Chưa xác nhận lệnh nhà máy; kiểm tra trạng thái trước khi thử lại.", last);
            }
            finally { lock (gate) current.MutationBusy = false; }
        }
        #endregion

    }

}
