// 08 · Dữ liệu nhà máy
// Snapshot công đoạn, vai trò và sự kiện sản xuất. ROS là nguồn xác nhận số lượng và trạng thái.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Linq;
using System.Runtime.Serialization;
using System.Text.RegularExpressions;
using System.Xml.Linq;

namespace SCADA_AMR.Models
{
    #region FactoryStation · dữ liệu hoặc chức năng chuyên biệt
    public sealed class FactoryStation
    {
        public int Input, Output, ProcessState, ReservedIn, ReservedOut;
        public double Remaining;
        public long Completed;
    }
    #endregion

    #region FactoryRobot · dữ liệu hoặc chức năng chuyên biệt
    public sealed class FactoryRobot
    {
        public string SessionId, RobotId, TaskId, Phase, Source, Destination, Station, LegId, Reason;
        public string Role, PendingRole;
        public string NavigationState, NavigationReason;
        public string ControlMode;
        public int Step, CargoStage;
        public long Revision, AssignmentRevision;
        public bool Suspended;
        public DateTime? AssignedUtc;
    }
    #endregion

    #region FactorySnapshot · dữ liệu hoặc chức năng chuyên biệt
    public sealed class FactorySnapshot
    {
        public string SessionId, LayoutRevision, Mode, Status;
        public long Revision, FirstEvent, LastEvent;
        public bool Running;
        public FactoryStation[] Stations;
        public int[] Cargo;
        // RobotIds[i] xác định chủ của Cargo[i], không suy ra từ số thứ tự tên.
        public string[] RobotIds;
        public long[] Totals;
        public FactoryRobot[] Robots = new FactoryRobot[0];
    }
    #endregion

    #region FactoryRoles · dữ liệu hoặc chức năng chuyên biệt
    public static class FactoryRoles
    {
        public static readonly string[] Codes = { "upstream", "middle", "downstream", "any", "disabled" };
        public static readonly string[] StationNames = { "Nguyên liệu", "Cắt phôi", "Gia công CNC", "Mài / tẩy ba via", "Rửa / sấy", "Lắp ráp", "Kiểm tra chất lượng", "Đóng gói / thành phẩm" };
        public static string Name(string code)
        {
            switch(code) { case "upstream": return "Thực hiện công đoạn 01–03"; case "middle": return "Thực hiện công đoạn 03–05";
                case "downstream": return "Thực hiện công đoạn 05–08"; case "any": return "Hỗ trợ toàn nhà máy";
                case "disabled": return "Không nhận chuyến mới"; default: return "Chưa phân công"; }
        }
    }
    #endregion

    #region WarehouseEvent · dữ liệu hoặc chức năng chuyên biệt
    public sealed class WarehouseEvent
    {
        public long Sequence;
        public double SimulationTime;
        public DateTime? UtcTime,StartedUtc;
        public double? RealElapsedSeconds;
        public string Kind, RobotId, TaskId, Location;
        public int Delta, Quantity;
    }
    #endregion

    #region WarehouseEvents · dữ liệu hoặc chức năng chuyên biệt
    public sealed class WarehouseEvents
    {
        public string SessionId;
        public long FirstEvent, LastEvent, NextCursor;
        public WarehouseEvent[] Events;
    }
    #endregion

    #region RealtimeStamp · dữ liệu hoặc chức năng chuyên biệt
    internal static class RealtimeStamp
    {
        internal static DateTime? Read(XElement root,string name)
        {
            if(root.Element(name)==null)return null;
            long? value=StrictJson.Integer(root,name,true);
            if(!value.HasValue)return null;
            if(value<0 || value>253402300799999L)throw new SerializationException("Mốc UTC ngoài miền.");
            return DateTimeOffset.FromUnixTimeMilliseconds(value.Value).UtcDateTime;
        }
    }
    #endregion

}
