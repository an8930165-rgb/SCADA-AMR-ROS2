// BẢN ĐỒ ĐỌC CODE · FACTORY / 4 ROBOT
// 1. Program.cs: Main mở Form1. Toàn bộ Form1.* là các phần của một lớp/cửa sổ.
// 2. Factory/UI/Form1.cs + Designer: khởi tạo, kết nối và bố cục.
// 3. UI/Form1.Operations: chọn robot, gửi đích, tiếp quản, jog và dừng toàn đội.
// 4. UI/Form1.Production: gửi lệnh Auto và nhận snapshot do ROS quản lý.
// 5. Models: đọc các kiểu dữ liệu trước khi đọc Networking/JsonProtocol.
// 6. Networking: FleetClient → TelemetryClient/ControlClient → Commands/JsonProtocol.
// 7. UI/Form1.Monitoring + Controls: dữ liệu đã nhận được chuyển thành thẻ/map/đồ thị.
// 8. UI/Form1.History + Services: cảnh báo, lưu lịch sử và xuất Excel.
// Legacy giữ tương thích regular; Archive chỉ là bản lưu, không tham gia build.
// Thông tin robot lấy từ roster ROS; bốn robot là kịch bản mục tiêu, không phải giới hạn hardcode.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace SCADA_AMR
{
    // Điểm khởi động ứng dụng Windows: Main tạo Form1 rồi chạy vòng xử lý sự kiện.
    // Sau đó các thao tác nhấn nút, timer và dữ liệu UDP lần lượt cập nhật màn hình.
    internal static class Program
    {
        /// <summary>
        /// The main entry point for the application.
        /// </summary>
        // STAThread chọn mô hình luồng phù hợp với các thành phần giao diện Windows.
        [STAThread]
        static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            // Vòng lặp này duy trì cửa sổ cho đến khi người dùng đóng Form1.
            Application.Run(new Form1());
        }
    }
}
