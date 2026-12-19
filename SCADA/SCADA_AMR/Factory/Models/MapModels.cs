// 10 · Mặt bằng
// Đọc ảnh/map, hình học và profile layout; chuyển tọa độ map sang tọa độ vẽ. Factory là mặt bằng vận hành chính.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Collections.ObjectModel;
using System.Linq;
using System.Xml.Linq;

namespace SCADA_AMR.Models
{
    #region LayoutInfo · dữ liệu hoặc chức năng chuyên biệt
    // Bố cục ROS được nhận diện bằng cả map và world, không chỉ tên hiển thị.
    public sealed class LayoutInfo
    {
        public string LayoutId { get; set; }
        public string Name { get; set; }
        public string MapIdentity { get; set; }
        public string WorldHash { get; set; }
        public string Revision { get; set; }
        public bool Ready { get; set; }
        public bool Matches(LayoutInfo other)
        {
            return other != null && LayoutId == other.LayoutId && MapIdentity == other.MapIdentity &&
                WorldHash == other.WorldHash && Revision == other.Revision;
        }
        public LayoutInfo Copy() { return (LayoutInfo)MemberwiseClone(); }
        public void Validate()
        {
            if (LayoutId != "current" && LayoutId != "regular" && LayoutId != "factory") throw new InvalidDataException("Bố cục ROS chưa được hỗ trợ.");
            foreach (string value in new[] { MapIdentity, WorldHash, Revision })
                if (value == null || !Regex.IsMatch(value, "\\A[0-9a-f]{64}\\z"))
                    throw new InvalidDataException("Dấu vân tay bố cục không hợp lệ.");
        }
    }
    #endregion

    #region LayoutProfile · dữ liệu hoặc chức năng chuyên biệt

    public static class LayoutProfile
    {
        // Mỗi thư mục có YAML/PGM/XML riêng. LoadForMap kiểm XML khớp raster.
        public static WarehouseMap Open(string id, out LayoutInfo info)
        {
            if (id != "current" && id != "regular" && id != "factory") throw new ArgumentException("Unknown layout");
            var map = WarehouseMap.Load(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,
                "Assets", "Map", "Profiles", id, "warehouse_map.yaml"));
            try
            {
                var layout = WarehouseLayout.LoadForMap(map);
                string revision;
                using (var hash = SHA256.Create())
                    revision = BitConverter.ToString(hash.ComputeHash(Encoding.UTF8.GetBytes(
                        id + map.Identity + layout.SourceWorldSha256))).Replace("-", "").ToLowerInvariant();
                info = new LayoutInfo { LayoutId = id, Name = id == "current" ? "Kho hiện tại" : id == "regular" ? "Kho kệ đồng nhất" : "Nhà máy nhiều công đoạn",
                    MapIdentity = map.Identity, WorldHash = layout.SourceWorldSha256, Revision = revision, Ready = true };
                info.Validate();
                return map;
            }
            catch { map.Dispose(); throw; }
        }
    }
    #endregion

    #region WarehouseMap · dữ liệu hoặc chức năng chuyên biệt
    // Bản đồ tĩnh được triển khai cùng WinForms qua YAML/PGM; UDP chỉ mang trạng thái và đường đi robot.
    // Resolution (m/pixel) và origin [x,y,yaw] nối raster với hệ tọa độ map của ROS.
    /// <summary>Local ROS map image and its metric transform. No map data arrives over UDP.</summary>
    // YAML chứa thông số bản đồ, PGM chứa ô ảnh; cả hai là tài nguyên tĩnh trong Assets/Map.
    public sealed class WarehouseMap : IDisposable
    {
        public Bitmap Image { get; private set; }
        public int Width { get { return Image.Width; } }
        public int Height { get { return Image.Height; } }
        public double Resolution { get; private set; }
        public double OriginX { get; private set; }
        public double OriginY { get; private set; }
        public double OriginYaw { get; private set; }
        public string SourcePath { get; private set; }
        public string Identity { get; private set; }
        public double OccupiedThreshold { get; private set; }
        public double FreeThreshold { get; private set; }
        public bool Negate { get; private set; }

        // Đọc tập trường YAML đơn giản do map saver xuất, kiểm tra transform/ngưỡng rồi nạp raster PGM.
        public static WarehouseMap Load(string yamlPath)
        {
            var fields = new Dictionary<string, string>(StringComparer.Ordinal);
            foreach (string rawLine in File.ReadAllLines(yamlPath))
            {
                string line = StripComment(rawLine).Trim();
                if (line.Length == 0) continue;
                int colon = line.IndexOf(':');
                if (colon <= 0) throw new InvalidDataException("Map YAML cần các trường key: value đơn giản.");
                string key = line.Substring(0, colon).Trim();
                if (fields.ContainsKey(key)) throw new InvalidDataException("Trùng trường map YAML: " + key);
                fields.Add(key, line.Substring(colon + 1).Trim());
            }
            if (!fields.ContainsKey("image") || !fields.ContainsKey("resolution") || !fields.ContainsKey("origin"))
                throw new InvalidDataException("Map YAML thiếu image, resolution hoặc origin.");
            // resolution phải dương; origin có đúng ba số hữu hạn để phép đổi tọa độ có nghĩa.
            double resolution = ParseFinite(fields["resolution"]);
            if (resolution <= 0) throw new InvalidDataException("Độ phân giải map phải lớn hơn 0.");
            string origin = fields["origin"];
            if (!origin.StartsWith("[", StringComparison.Ordinal) || !origin.EndsWith("]", StringComparison.Ordinal))
                throw new InvalidDataException("origin cần dạng [x, y, yaw].");
            string[] parts = origin.Substring(1, origin.Length - 2).Split(',');
            if (parts.Length != 3) throw new InvalidDataException("origin phải có đúng ba giá trị.");
            double x = ParseFinite(parts[0]), y = ParseFinite(parts[1]), yaw = ParseFinite(parts[2]);
            string imageName = Unquote(fields["image"]);
            if (String.IsNullOrWhiteSpace(imageName)) throw new InvalidDataException("Tên ảnh map đang trống.");
            // Tên ảnh tương đối được giải theo thư mục YAML, nên có thể di chuyển cả bộ map sang máy Windows.
            string imagePath = Path.GetFullPath(Path.Combine(Path.GetDirectoryName(Path.GetFullPath(yamlPath)), imageName));
            // Trinary chia ô thành free/unknown/occupied theo xác suất; negate đảo ý nghĩa mức xám của ảnh.
            double occupied = fields.ContainsKey("occupied_thresh") ? ParseFinite(fields["occupied_thresh"]) : 0.65;
            double free = fields.ContainsKey("free_thresh") ? ParseFinite(fields["free_thresh"]) : 0.196;
            if (free < 0 || occupied > 1 || free >= occupied) throw new InvalidDataException("Ngưỡng occupied/free của map không hợp lệ.");
            string negate = fields.ContainsKey("negate") ? fields["negate"] : "0";
            if (negate != "0" && negate != "1") throw new InvalidDataException("negate phải bằng 0 hoặc 1.");
            if (fields.ContainsKey("mode") && Unquote(fields["mode"]) != "trinary")
                throw new InvalidDataException("Kiểm tra đích hiện chỉ hỗ trợ map mode trinary.");
            // Băm cả nội dung ảnh và thông số tọa độ/ngưỡng để đích đã lưu không bị dùng lại trên map khác.
            string identity;
            using (var hash = SHA256.Create())
            {
                // Bind persisted operator coordinates to map content and metric transform, not file location.
                byte[] metadata = Encoding.UTF8.GetBytes(String.Join("|", resolution.ToString("R", CultureInfo.InvariantCulture),
                    x.ToString("R", CultureInfo.InvariantCulture), y.ToString("R", CultureInfo.InvariantCulture), yaw.ToString("R", CultureInfo.InvariantCulture),
                    occupied.ToString("R", CultureInfo.InvariantCulture), free.ToString("R", CultureInfo.InvariantCulture), negate));
                hash.TransformBlock(metadata, 0, metadata.Length, metadata, 0);
                byte[] raster = File.ReadAllBytes(imagePath);
                hash.TransformFinalBlock(raster, 0, raster.Length);
                identity = BitConverter.ToString(hash.Hash).Replace("-", "").ToLowerInvariant();
            }
            return new WarehouseMap
            {
                Image = LoadPgm(imagePath), Resolution = resolution, OriginX = x, OriginY = y,
                OriginYaw = yaw, SourcePath = Path.GetFullPath(yamlPath), Identity = identity,
                OccupiedThreshold = occupied, FreeThreshold = free, Negate = negate == "1"
            };
        }

        // Dấu # chỉ bắt đầu comment ngoài dấu nháy, giữ nguyên đường dẫn ảnh chứa # trong chuỗi trích dẫn.
        private static string StripComment(string value)
        {
            char quote = '\0';
            for (int index = 0; index < value.Length; index++)
            {
                char c = value[index];
                if ((c == '\'' || c == '"') && (quote == '\0' || quote == c)) quote = quote == '\0' ? c : '\0';
                else if (c == '#' && quote == '\0') return value.Substring(0, index);
            }
            return value;
        }
        // Bỏ cặp dấu nháy ngoài của giá trị YAML đơn giản trước khi dùng làm đường dẫn hoặc mode.
        private static string Unquote(string value)
        {
            if (value.Length >= 2 && ((value[0] == '"' && value[value.Length - 1] == '"') ||
                (value[0] == '\'' && value[value.Length - 1] == '\''))) return value.Substring(1, value.Length - 2);
            return value;
        }
        // Dấu chấm thập phân cố định theo YAML ROS, không phụ thuộc thiết lập vùng trên máy Windows.
        private static double ParseFinite(string value)
        {
            double result;
            if (!Double.TryParse(value.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out result) ||
                Double.IsNaN(result) || Double.IsInfinity(result)) throw new InvalidDataException("Số không hợp lệ trong map YAML.");
            return result;
        }

        // Tọa độ ảnh có Y hướng xuống, map có Y hướng lên: đảo Y theo Height rồi scale, quay và tịnh tiến.
        // Đây là tọa độ biên pixel liên tục; việc chọn ô occupancy bên dưới dùng floor riêng.
        // Coordinates are continuous image boundaries: top-left=(0,0), bottom-left=(0,Height).
        // Ví dụ resolution = 0,05 m/pixel: 20 pixel tương ứng 1 m trước khi quay và cộng origin.
        public PointF PixelToWorld(double imageX, double imageY)
        {
            double x = imageX * Resolution, y = (Height - imageY) * Resolution;
            double c = Math.Cos(OriginYaw), s = Math.Sin(OriginYaw);
            return new PointF((float)(OriginX + c * x - s * y), (float)(OriginY + s * x + c * y));
        }
        // Phép nghịch đảo: trừ origin, quay -OriginYaw, chia resolution rồi đảo trục Y về hệ ảnh.
        public PointF WorldToPixel(double worldX, double worldY)
        {
            double x = worldX - OriginX, y = worldY - OriginY;
            double c = Math.Cos(OriginYaw), s = Math.Sin(OriginYaw);
            return new PointF((float)((c * x + s * y) / Resolution), (float)(Height - (-s * x + c * y) / Resolution));
        }

        // Kiểm tra một ô đích trên map tĩnh; footprint robot, khoảng hở và khả năng tới đích do Nav2 xét tiếp.
        /// <summary>Preliminary point-cell validation only; Nav2 validates the robot footprint and reachability.</summary>
        public bool IsFree(double worldX, double worldY, out string reason)
        {
            if (Double.IsNaN(worldX) || Double.IsInfinity(worldX) || Double.IsNaN(worldY) || Double.IsInfinity(worldY))
            { reason = "Tọa độ không hợp lệ."; return false; }
            double dx = worldX - OriginX, dy = worldY - OriginY;
            double c = Math.Cos(OriginYaw), s = Math.Sin(OriginYaw);
            // Quay ngược về lưới ROS rồi floor để chọn đúng ô; rowFromBottom được đổi sang hàng ảnh từ trên xuống.
            int column = (int)Math.Floor((c * dx + s * dy) / Resolution);
            int rowFromBottom = (int)Math.Floor((-s * dx + c * dy) / Resolution);
            if (column < 0 || column >= Width || rowFromBottom < 0 || rowFromBottom >= Height)
            { reason = "Vị trí nằm ngoài bản đồ."; return false; }
            // Mức xám 0..1 chuyển thành occupancy: thông thường đen là vật cản, trắng là ô trống.
            // Chỉ occupancy < free_thresh là free; khoảng giữa hai ngưỡng là unknown và không nhận làm đích.
            double grey = Image.GetPixel(column, Height - 1 - rowFromBottom).R / 255.0;
            double occupancy = Negate ? grey : 1.0 - grey;
            if (occupancy > OccupiedThreshold) { reason = "Vị trí nằm trong ô vật cản trên map tĩnh."; return false; }
            if (occupancy >= FreeThreshold) { reason = "Vị trí thuộc vùng chưa biết trên map tĩnh."; return false; }
            reason = "Ô trống trên map tĩnh; Nav2 sẽ kiểm tra đường đi và khoảng hở."; return true;
        }

        // P2 lưu mẫu mức xám bằng ASCII, P5 lưu byte nhị phân; cả hai được đổi sang Bitmap RGB 24 bit để vẽ.
        private static Bitmap LoadPgm(string path)
        {
            byte[] data = File.ReadAllBytes(path);
            int offset = 0;
            string format = Token(data, ref offset);
            if (format != "P5" && format != "P2") throw new InvalidDataException("Chỉ hỗ trợ map PGM P5 hoặc P2.");
            int width = PositiveInt(Token(data, ref offset)), height = PositiveInt(Token(data, ref offset));
            int maximum = PositiveInt(Token(data, ref offset));
            // Ràng buộc kích thước/số pixel và mức xám để tránh cấp phát ảnh quá lớn hoặc đọc mẫu không hỗ trợ.
            if (maximum > 65535 || width > 20000 || height > 20000 || (long)width * height > 25000000)
                throw new InvalidDataException("Kích thước hoặc mức xám PGM vượt giới hạn.");
            // Header P5 kết thúc sau một dấu phân cách (CRLF được xử lý cùng); các byte sau đó là pixel thật.
            // Không bỏ tiếp dấu cách/# vì các giá trị byte này cũng có thể chính là mẫu mức xám.
            // P5 has exactly one whitespace separator before binary pixels. Do not skip pixel values
            // such as LF, space, or '#' by treating the raster as header text.
            if (format == "P5")
            {
                if (offset >= data.Length || !Space(data[offset])) throw new InvalidDataException("Thiếu dấu cách trước dữ liệu PGM.");
                byte separator = data[offset++];
                if (separator == 13 && offset < data.Length && data[offset] == 10) offset++;
                int sampleBytes = maximum < 256 ? 1 : 2;
                if ((long)data.Length - offset < (long)width * height * sampleBytes)
                    throw new InvalidDataException("Dữ liệu ảnh PGM bị thiếu.");
            }
            var bitmap = new Bitmap(width, height, PixelFormat.Format24bppRgb);
            BitmapData bits = null;
            try
            {
                // LockBits ghi theo hàng bằng vùng nhớ bitmap; Stride có thể rộng hơn width*3 vì có byte đệm.
                bits = bitmap.LockBits(new Rectangle(0, 0, width, height), ImageLockMode.WriteOnly, PixelFormat.Format24bppRgb);
                var row = new byte[Math.Abs(bits.Stride)];
                for (int y = 0; y < height; y++)
                {
                    for (int x = 0; x < width; x++)
                    {
                        int sample;
                        if (format == "P2") sample = NonNegativeInt(Token(data, ref offset));
                        else if (maximum < 256) sample = data[offset++];
                        // Mẫu P5 16 bit lưu byte cao trước (big-endian); quy đổi 0..maximum về 0..255.
                        else { sample = (data[offset] << 8) | data[offset + 1]; offset += 2; }
                        if (sample > maximum) throw new InvalidDataException("Giá trị pixel PGM vượt mức xám tối đa.");
                        byte grey = (byte)Math.Round(sample * 255.0 / maximum);
                        row[x * 3] = grey; row[x * 3 + 1] = grey; row[x * 3 + 2] = grey;
                    }
                    Marshal.Copy(row, 0, IntPtr.Add(bits.Scan0, y * bits.Stride), row.Length);
                }
                bitmap.UnlockBits(bits); bits = null;
                return bitmap;
            }
            // Khi giải mã lỗi, mở khóa nếu còn giữ và Dispose bitmap để không rò tài nguyên GDI.
            catch { if (bits != null) bitmap.UnlockBits(bits); bitmap.Dispose(); throw; }
        }
        // Kích thước/mức xám cực đại phải dương, trong khi giá trị từng pixel cho phép bằng 0.
        private static int PositiveInt(string token)
        {
            int value = NonNegativeInt(token);
            if (value == 0) throw new InvalidDataException("Giá trị PGM phải lớn hơn 0.");
            return value;
        }
        private static int NonNegativeInt(string token)
        {
            int value;
            if (!Int32.TryParse(token, NumberStyles.None, CultureInfo.InvariantCulture, out value) || value < 0)
                throw new InvalidDataException("Số nguyên PGM không hợp lệ.");
            return value;
        }
        private static bool Space(byte value) { return value == 9 || value == 10 || value == 13 || value == 32 || value == 11 || value == 12; }
        // Tokenizer cho header/P2 bỏ khoảng trắng và comment #, nhưng P5 không dùng nó trong phần raster.
        private static string Token(byte[] data, ref int offset)
        {
            while (offset < data.Length)
            {
                if (Space(data[offset])) { offset++; continue; }
                if (data[offset] == '#') { while (offset < data.Length && data[offset] != 10 && data[offset] != 13) offset++; continue; }
                break;
            }
            int start = offset;
            while (offset < data.Length && !Space(data[offset]) && data[offset] != '#') offset++;
            if (start == offset) throw new InvalidDataException("Thiếu dữ liệu trong PGM.");
            return Encoding.ASCII.GetString(data, start, offset - start);
        }
        // Bitmap giữ tài nguyên hệ điều hành; bên sở hữu map gọi Dispose khi thay map hoặc đóng ứng dụng.
        public void Dispose() { if (Image != null) Image.Dispose(); }
    }
    #endregion

    #region WarehouseFeature · dữ liệu hoặc chức năng chuyên biệt
    // Một đối tượng hình học 2D xuất từ warehouse.world, cùng đơn vị mét và frame map với robot.
    // Role quyết định cách vẽ/kiểm tra, Shape quyết định phép hình học box hoặc circle.
    /// <summary>A metric floorplan feature exported from one model in warehouse.world.</summary>
    public sealed class WarehouseFeature
    {
        public string Id { get; private set; }
        public string Role { get; private set; }
        public string Label { get; private set; }
        public string Shape { get; private set; }
        public double X { get; private set; }
        public double Y { get; private set; }
        public double Yaw { get; private set; }
        public double Width { get; private set; }
        public double Height { get; private set; }
        public double Radius { get; private set; }

        // Kiểm tra schema hình học: vị trí/hướng hữu hạn, kích thước dương và role thuộc tập đã hỗ trợ.
        internal WarehouseFeature(XElement element)
        {
            Id = WarehouseLayout.Required(element, "id"); Role = WarehouseLayout.Required(element, "role");
            Label = (string)element.Attribute("label") ?? ""; Shape = WarehouseLayout.Required(element, "shape");
            X = WarehouseLayout.Number(element, "x"); Y = WarehouseLayout.Number(element, "y"); Yaw = WarehouseLayout.Number(element, "yaw");
            if (Shape == "box") { Width = WarehouseLayout.Number(element, "width"); Height = WarehouseLayout.Number(element, "height"); }
            else if (Shape == "circle") { Radius = WarehouseLayout.Number(element, "radius"); Width = Height = 2 * Radius; }
            else throw new InvalidDataException("Hình học sơ đồ kho không được hỗ trợ: " + Shape);
            if (Width <= 0 || Height <= 0 || Width > 10000 || Height > 10000) throw new InvalidDataException("Kích thước sơ đồ kho không hợp lệ: " + Id);
            if (!new[] { "wall", "shelf", "zone", "divider", "landmark", "machine", "buffer" }.Contains(Role)) throw new InvalidDataException("Loại đối tượng sơ đồ kho không hợp lệ: " + Id);
        }
        // Tạo bốn góc quanh tâm cục bộ, quay theo yaw rồi tịnh tiến tới vị trí world của đối tượng.
        // Với circle, Width/Height tạo khung vuông bao quanh để tính vùng hiển thị.
        public PointF[] Corners()
        {
            var corners = new[] { new PointF((float)(-Width / 2), (float)(-Height / 2)), new PointF((float)(Width / 2), (float)(-Height / 2)),
                new PointF((float)(Width / 2), (float)(Height / 2)), new PointF((float)(-Width / 2), (float)(Height / 2)) };
            double c = Math.Cos(Yaw), s = Math.Sin(Yaw);
            return corners.Select(p => new PointF((float)(X + c * p.X - s * p.Y), (float)(Y + s * p.X + c * p.Y))).ToArray();
        }
        // Circle dùng khoảng cách tới tâm; box quay điểm về trục cục bộ rồi so với nửa chiều dài/rộng.
        public bool Contains(double x, double y)
        {
            double dx = x - X, dy = y - Y;
            if (Shape == "circle") return dx * dx + dy * dy <= Radius * Radius;
            double c = Math.Cos(Yaw), s = Math.Sin(Yaw);
            return Math.Abs(c * dx + s * dy) <= Width / 2 && Math.Abs(-s * dx + c * dy) <= Height / 2;
        }
    }
    #endregion

    #region WarehouseLayout · dữ liệu hoặc chức năng chuyên biệt

    // Mặt bằng vector phục vụ hiển thị và kiểm tra bổ sung; raster WarehouseMap vẫn quyết định occupancy.
    /// <summary>Display geometry in ROS map metres. Occupancy is still validated by WarehouseMap.</summary>
    // XML vector lưu hình kệ/tường/vùng để nhìn rõ trên SCADA; nó không thay bản đồ Nav2 bên ROS.
    public sealed class WarehouseLayout
    {
        public ReadOnlyCollection<WarehouseFeature> Features { get; private set; }
        public string SourceWorld { get; private set; }
        public string SourceWorldSha256 { get; private set; }
        public string MapIdentity { get; private set; }
        public RectangleF Bounds { get; private set; }
        // Tệp layout đi cùng YAML/PGM trong một thư mục để triển khai cả bộ tài nguyên bản đồ.
        public static WarehouseLayout LoadForMap(WarehouseMap map)
        {
            if (map == null) throw new ArgumentNullException("map");
            return Load(Path.Combine(Path.GetDirectoryName(map.SourcePath), "warehouse_layout.xml"), map);
        }
        // Chỉ nạp layout version 1, frame map, đơn vị mét và đúng dấu nhận diện/transform của map đang dùng.
        public static WarehouseLayout Load(string path, WarehouseMap map)
        {
            if (map == null) throw new ArgumentNullException("map");
            if (!File.Exists(path)) throw new FileNotFoundException("Thiếu mặt bằng 2D warehouse_layout.xml; cần triển khai cùng Assets/Map.", path);
            var root = XDocument.Load(path).Root;
            if (root == null || root.Name != "warehouseLayout" || Required(root, "version") != "1" ||
                Required(root, "frame") != "map" || Required(root, "units") != "m")
                throw new InvalidDataException("Định dạng hoặc hệ tọa độ của mặt bằng 2D không hợp lệ.");
            // So khớp cả hash, kích thước và origin/resolution; không chỉ dựa tên tệp để tránh sơ đồ lệch map.
            if (Required(root, "mapIdentity") != map.Identity || Number(root, "mapWidth") != map.Width || Number(root, "mapHeight") != map.Height ||
                Math.Abs(Number(root, "resolution") - map.Resolution) > 1e-10 || Math.Abs(Number(root, "originX") - map.OriginX) > 1e-10 ||
                Math.Abs(Number(root, "originY") - map.OriginY) > 1e-10 || Math.Abs(Number(root, "originYaw") - map.OriginYaw) > 1e-10)
                throw new InvalidDataException("Mặt bằng 2D không khớp map ROS hiện tại. Cần xuất lại hình học và kiểm tra tọa độ; không dùng sơ đồ cũ.");
            // Số lượng có giới hạn và ID duy nhất; bộ sưu tập chỉ đọc ngăn UI thay geometry sau khi nạp.
            var features = root.Elements("feature").Select(e => new WarehouseFeature(e)).ToList();
            if (features.Count == 0 || features.Count > 1000 || features.Select(f => f.Id).Distinct(StringComparer.Ordinal).Count() != features.Count)
                throw new InvalidDataException("Danh sách đối tượng sơ đồ kho bị trống, trùng tên hoặc vượt giới hạn.");
            // Bao toàn bộ các góc đã đổi sang map để lấy Bounds phục vụ căn khung hiển thị.
            var points = features.SelectMany(f => f.Corners()).ToArray();
            return new WarehouseLayout { Features = features.AsReadOnly(), SourceWorld = Required(root, "sourceWorld"),
                SourceWorldSha256 = Required(root, "sourceWorldSha256"), MapIdentity = map.Identity,
                Bounds = RectangleF.FromLTRB(points.Min(p => p.X), points.Min(p => p.Y), points.Max(p => p.X), points.Max(p => p.Y)) };
        }
        // Chặn thêm phần đặc của mô hình kho, kể cả vùng giữa vật thể chưa được raster PGM tô occupied.
        // Zone biểu diễn vùng sàn nên không tính là vật cản trong bước kiểm tra cục bộ này.
        /// <summary>Reject points inside a known solid footprint, including PGM interiors not labelled occupied.
        /// This is an extra local preflight check; Nav2 still checks clearance and reachability.</summary>
        // Chỉ kiểm tra điểm nằm trong vật thể đặc; khoảng hở toàn thân robot vẫn cần ROS/Nav2 xét.
        public bool IsObstacle(double x, double y)
        {
            if (Double.IsNaN(x) || Double.IsInfinity(x) || Double.IsNaN(y) || Double.IsInfinity(y)) return true;
            return Features.Any(f => f.Role != "zone" && f.Contains(x, y));
        }
        // Tra đúng ID dùng cho nhãn/đích; At dùng hit-test theo điểm rê chuột trong tọa độ map.
        public WarehouseFeature Find(string id) { return Features.FirstOrDefault(f => f.Id == id); }
        public WarehouseFeature At(double x, double y)
        {
            // Ưu tiên vật thể vẽ trên cùng (duyệt ngược), rồi mới mô tả zone sàn nằm bên dưới.
            // Objects drawn over a floor zone take priority in the hover description.
            return Features.Reverse().FirstOrDefault(f => f.Role != "zone" && f.Contains(x, y)) ?? Features.FirstOrDefault(f => f.Role == "zone" && f.Contains(x, y));
        }
        // Thuộc tính bắt buộc không được thiếu/trống để lỗi tài nguyên xuất ra được phát hiện lúc nạp.
        internal static string Required(XElement element, string name)
        {
            string value = (string)element.Attribute(name);
            if (String.IsNullOrWhiteSpace(value)) throw new InvalidDataException("Sơ đồ kho thiếu trường " + name + ".");
            return value;
        }
        // Số XML dùng dấu chấm độc lập cấu hình vùng, từ chối NaN/vô cực trước khi tính toán hình học.
        internal static double Number(XElement element, string name)
        {
            double value;
            if (!Double.TryParse(Required(element, name), NumberStyles.Float, CultureInfo.InvariantCulture, out value) || Double.IsNaN(value) || Double.IsInfinity(value))
                throw new InvalidDataException("Số không hợp lệ trong sơ đồ kho: " + name);
            return value;
        }
    }
    #endregion

}
