// 20 · Xuất Excel
// Tạo workbook Open XML có tiêu đề, định dạng, căn giữa và đường viền. Chỉ xuất dữ liệu đã có, không tạo thêm kết quả vận hành.
// Thứ tự đọc: Program → UI → Models → Networking → Controls/Services.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Xml;
using System.Xml.Linq;

namespace SCADA_AMR.Services
{
    #region ReportSheet · dữ liệu hoặc chức năng chuyên biệt
    public sealed class ReportSheet
    {
        public string Name, Title, Scope, Summary;
        // Cột thời lượng thực giữ giá trị giây ở nguồn, chỉ đổi cách hiển thị trong Excel.
        public int[] DurationColumns=new int[0];
        public string[] Headers;
        public double[] Widths;
        public readonly List<string> Notes=new List<string>();
        public readonly List<object[]> Rows=new List<object[]>();
    }
    #endregion

    #region SimulationSeconds · dữ liệu hoặc chức năng chuyên biệt
    public sealed class SimulationSeconds
    {
        public readonly double Value;
        public SimulationSeconds(double value){Value=value;}
    }
    #endregion

    #region ExcelReportWriter · dữ liệu hoặc chức năng chuyên biệt
    public static class ExcelReportWriter
    {
        static readonly XNamespace S="http://schemas.openxmlformats.org/spreadsheetml/2006/main";
        static readonly XNamespace R="http://schemas.openxmlformats.org/officeDocument/2006/relationships";
        static readonly XNamespace P="http://schemas.openxmlformats.org/package/2006/relationships";
        static readonly XNamespace C="http://schemas.openxmlformats.org/package/2006/content-types";
        static string Col(int n){string s="";for(n++;n>0;n=(n-1)/26)s=(char)('A'+(n-1)%26)+s;return s;}
        static string Clean(string s){return new string((s??"").Where(XmlConvert.IsXmlChar).ToArray());}
        // Excel dành style 0 cho Normal. Mọi ô báo cáo phải dùng style tường minh từ 1
        // để Excel không bỏ qua căn giữa/đường viền của các ô nền trắng.
        static XElement Cell(int column,int row,object value,int style=0)
        {
            var c=new XElement(S+"c",new XAttribute("r",Col(column)+row),new XAttribute("s",style+1));
            if(value is DateTime){c.Add(new XElement(S+"v",((DateTime)value).ToOADate().ToString("R",CultureInfo.InvariantCulture)));}
            else if(value is SimulationSeconds){c.Add(new XElement(S+"v",((SimulationSeconds)value).Value.ToString("R",CultureInfo.InvariantCulture)));}
            else if(value is double || value is float || value is int || value is long || value is decimal)
            {double n=Convert.ToDouble(value,CultureInfo.InvariantCulture);if(!Double.IsNaN(n)&&!Double.IsInfinity(n))c.Add(new XElement(S+"v",Convert.ToString(value,CultureInfo.InvariantCulture)));}
            else {c.SetAttributeValue("t","inlineStr");c.Add(new XElement(S+"is",new XElement(S+"t",new XAttribute(XNamespace.Xml+"space","preserve"),Clean(value==null ? "—" : value.ToString()))));}
            return c;
        }
        static void Put(ZipArchive zip,string path,XElement root)
        {
            var e=zip.CreateEntry(path,CompressionLevel.Optimal);
            using(var stream=e.Open())using(var writer=XmlWriter.Create(stream,new XmlWriterSettings{Encoding=new UTF8Encoding(false),Indent=false}))
                new XDocument(new XDeclaration("1.0","utf-8","yes"),root).Save(writer);
        }
        // Ghi ra tệp tạm rồi thay thế nguyên tử: lỗi/Excel đang khóa không làm hỏng báo cáo cũ.
        public static void Write(string path,DateTimeOffset exportedAt,params ReportSheet[] sheets)
        {
            if(sheets==null || sheets.Length==0)throw new ArgumentException("Báo cáo cần ít nhất một sheet.");
            if(!String.Equals(Path.GetExtension(path),".xlsx",StringComparison.OrdinalIgnoreCase))throw new ArgumentException("Cần lưu định dạng .xlsx.");
            if(sheets.Select(x=>x.Name).Distinct(StringComparer.OrdinalIgnoreCase).Count()!=sheets.Length)throw new ArgumentException("Trùng tên sheet.");
            foreach(var s in sheets)if(String.IsNullOrWhiteSpace(s.Name)||s.Name.Length>31||s.Name.IndexOfAny(new[]{'[',']',':','*','?','/','\\'})>=0 || s.Headers==null||s.Headers.Length==0 || s.Rows.Any(r=>r.Length!=s.Headers.Length))throw new ArgumentException("Bảng báo cáo không hợp lệ.");
            path=Path.GetFullPath(path);string temp=path+"."+Guid.NewGuid().ToString("N")+".tmp";
            try
            {
                using(var output=new FileStream(temp,FileMode.CreateNew,FileAccess.Write,FileShare.None))
                using(var zip=new ZipArchive(output,ZipArchiveMode.Create))
                {
                    var types=new XElement(C+"Types",new XElement(C+"Default",new XAttribute("Extension","rels"),new XAttribute("ContentType","application/vnd.openxmlformats-package.relationships+xml")),new XElement(C+"Default",new XAttribute("Extension","xml"),new XAttribute("ContentType","application/xml")));
                    Action<string,string> type=(part,content)=>types.Add(new XElement(C+"Override",new XAttribute("PartName",part),new XAttribute("ContentType",content)));
                    type("/xl/workbook.xml","application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml");type("/xl/styles.xml","application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml");
                    var bookSheets=new XElement(S+"sheets");var definitions=new XElement(S+"definedNames");var rels=new XElement(P+"Relationships");
                    for(int i=0;i<sheets.Length;i++)
                    {
                        string n=(i+1).ToString(CultureInfo.InvariantCulture),sid="rId"+n;
                        bookSheets.Add(new XElement(S+"sheet",new XAttribute("name",sheets[i].Name),new XAttribute("sheetId",n),new XAttribute(R+"id",sid)));
                        rels.Add(new XElement(P+"Relationship",new XAttribute("Id",sid),new XAttribute("Type",R.NamespaceName+"/worksheet"),new XAttribute("Target","worksheets/sheet"+n+".xml")));
                        type("/xl/worksheets/sheet"+n+".xml","application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml");
                        BuildSheet(zip,sheets[i],i+1,exportedAt,type);
                        string quoted="'"+sheets[i].Name.Replace("'","''")+"'!";
                        definitions.Add(new XElement(S+"definedName",new XAttribute("name","_xlnm.Print_Titles"),new XAttribute("localSheetId",i),quoted+"$1:$"+HeaderRow(sheets[i])));
                    }
                    rels.Add(new XElement(P+"Relationship",new XAttribute("Id","styles"),new XAttribute("Type",R.NamespaceName+"/styles"),new XAttribute("Target","styles.xml")));
                    Put(zip,"xl/workbook.xml",new XElement(S+"workbook",new XAttribute(XNamespace.Xmlns+"r",R),new XElement(S+"bookViews",new XElement(S+"workbookView")),bookSheets,definitions));
                    Put(zip,"xl/_rels/workbook.xml.rels",rels);Put(zip,"xl/styles.xml",Styles());
                    Put(zip,"_rels/.rels",new XElement(P+"Relationships",new XElement(P+"Relationship",new XAttribute("Id","book"),new XAttribute("Type",R.NamespaceName+"/officeDocument"),new XAttribute("Target","xl/workbook.xml"))));
                    Put(zip,"[Content_Types].xml",types);
                }
                if(File.Exists(path))File.Replace(temp,path,null);else File.Move(temp,path);
            }
            finally {if(File.Exists(temp))File.Delete(temp);}
        }
        // Khối B · Dựng một sheet: nhận diện → tiêu đề → bảng → chú thích cuối trang.
        // Dữ liệu và phép tính thuộc nơi gọi; lớp này chỉ trình bày ảnh chụp báo cáo.
        static int HeaderRow(ReportSheet report){return String.IsNullOrWhiteSpace(report.Summary) ? 5 : 6;}
        static double Width(ReportSheet report,int column)
        {return report.Widths!=null && column<report.Widths.Length ? report.Widths[column] : 23;}
        static double TextHeight(string text,double width,double minimum=28)
        {
            double lines=(text??"").Split('\n').Sum(line=>Math.Max(1,Math.Ceiling(line.Length/Math.Max(1,width-2))));
            return Math.Min(408,Math.Max(minimum,lines*17+8));
        }
        static bool Number(object value)
        {return value is double || value is float || value is int || value is long || value is decimal;}
        static int StatusStyle(string heading,object value)
        {
            if(heading!="Kết quả" && heading!="Mức độ" && heading!="Trạng thái")return -1;
            string text=(value as string??"").Trim().ToLowerInvariant();
            if(text=="gián đoạn dữ liệu"||text=="lượt chờ bị ngắt"||text=="dừng do lỗi điều hướng")return 18;
            if(text=="được phép đi tiếp"||text=="đã di chuyển trở lại"||text=="đã kết thúc lượt chờ")return 15;
            if(text=="đang chờ giao thông"||text=="đã đổi đích"||text=="chuyển sang phục hồi")return 16;
            // Chỉ tô các cột trạng thái; không suy diễn cảnh báo từ nội dung ghi chú.
            if((text=="gián đoạn" || text.StartsWith("gián đoạn ·")) || text.Contains("thất bại") || text=="lỗi")return 18;
            if(text=="kết thúc" || text.StartsWith("kết thúc ·"))return 15;
            if(text=="đang wait" || text.StartsWith("đang wait ·"))return 16;
            if(text.Contains("thành công") || text.Contains("hoàn thành") || text=="đang rảnh" || text=="chờ hàng")return 15;
            if(text.Contains("hủy") || text.Contains("huỷ") || text=="cảnh báo" || text.StartsWith("chờ"))return 16;
            if(text=="thông tin" || text=="đang gia công" || text=="đang thực hiện" || text=="cấp nguyên liệu")return 17;
            return -1;
        }
        static void BuildSheet(ZipArchive zip,ReportSheet report,int id,DateTimeOffset at,Action<string,string> type)
        {
            int columns=report.Headers.Length,header=HeaderRow(report);
            var rows=report.Rows;
            if(rows.Count==0){var empty=new object[columns];empty[0]="Chưa có dữ liệu";rows=new List<object[]>{empty};}
            int bodyLast=header+rows.Count;
            var notes=report.Notes.Where(n=>!String.IsNullOrWhiteSpace(n)).ToArray();
            int last=bodyLast+(notes.Length==0 ? 0 : 1+notes.Length);
            string end=Col(columns-1),range="A"+header+":"+end+bodyLast;
            double totalWidth=Enumerable.Range(0,columns).Sum(c=>Width(report,c));
            var data=new XElement(S+"sheetData");var merges=new XElement(S+"mergeCells");
            Action<int,int,int> merge=(row,first,final)=>{if(final>first)merges.Add(new XElement(S+"mergeCell",new XAttribute("ref",Col(first)+row+":"+Col(final)+row)));};
            Action<int,string,int,double> caption=(row,text,style,height)=>{
                data.Add(new XElement(S+"row",new XAttribute("r",row),new XAttribute("ht",height),new XAttribute("customHeight",1),Cell(0,row,text,style)));
                merge(row,0,columns-1);
            };
            var brand=new XElement(S+"row",new XAttribute("r",1),new XAttribute("ht",28),new XAttribute("customHeight",1));
            if(columns==1)brand.Add(Cell(0,1,"SCADA AMR · NHÀ MÁY FACTORY",10));
            else{
                int middle=columns/2;brand.Add(Cell(0,1,"SCADA AMR",10),Cell(middle,1,"NHÀ MÁY FACTORY",11));
                merge(1,0,middle-1);merge(1,middle,columns-1);
            }
            data.Add(brand,new XElement(S+"row",new XAttribute("r",2),new XAttribute("ht",12),new XAttribute("customHeight",1)));
            caption(3,report.Title,8,TextHeight(report.Title,totalWidth/2,38));
            string metadata="Xuất lúc: "+at.ToString("dd/MM/yyyy HH:mm:ss zzz",CultureInfo.InvariantCulture)+"   |   Phạm vi: "+report.Scope;
            caption(4,metadata,9,TextHeight(metadata,totalWidth,30));
            if(header==6)caption(5,report.Summary,13,TextHeight(report.Summary,totalWidth,30));
            double headingHeight=Enumerable.Range(0,columns).Max(c=>TextHeight(report.Headers[c],Width(report,c),32));
            var headings=new XElement(S+"row",new XAttribute("r",header),new XAttribute("ht",headingHeight),new XAttribute("customHeight",1));
            for(int c=0;c<columns;c++)headings.Add(Cell(c,header,report.Headers[c],12));data.Add(headings);
            for(int r=0;r<rows.Count;r++)
            {
                double height=Enumerable.Range(0,columns).Max(c=>TextHeight(rows[r][c] as string,Width(report,c),30));
                var row=new XElement(S+"row",new XAttribute("r",header+r+1),new XAttribute("ht",height),new XAttribute("customHeight",1));
                for(int c=0;c<columns;c++){
                    object value=rows[r][c];bool duration=report.DurationColumns.Contains(c) && Number(value);
                    int style=(r%2)*4+(value is DateTime ? 1 : value is SimulationSeconds ? 2 : duration ? 3 : 0);
                    // Số nguyên không có dấu thập phân thừa; số lẻ hiển thị hai chữ số nhưng giữ nguyên giá trị gốc.
                    if(Number(value) && !duration && Convert.ToDouble(value,CultureInfo.InvariantCulture)%1!=0)style=19+r%2;
                    int status=StatusStyle(report.Headers[c],value);if(status>=0)style=status;
                    // Excel lưu thời lượng dưới dạng phần của một ngày. [m]:ss không quay về 0 sau 60 phút.
                    // Dữ liệu lịch sử trong SCADA vẫn là giây; giây mô phỏng cũ giữ định dạng s MP riêng.
                    if(duration)value=Convert.ToDouble(value,CultureInfo.InvariantCulture)/86400.0;
                    row.Add(Cell(c,header+r+1,value,style));
                }
                data.Add(row);
            }
            for(int n=0;n<notes.Length;n++)caption(bodyLast+2+n,notes[n],14,TextHeight(notes[n],totalWidth,24));
            var widths=new XElement(S+"cols");for(int c=0;c<columns;c++)widths.Add(new XElement(S+"col",new XAttribute("min",c+1),new XAttribute("max",c+1),new XAttribute("width",Width(report,c)),new XAttribute("customWidth",1)));
            var sheet=new XElement(S+"worksheet",new XAttribute(XNamespace.Xmlns+"r",R),
                new XElement(S+"sheetPr",new XElement(S+"tabColor",new XAttribute("rgb","FF346653")),new XElement(S+"pageSetUpPr",new XAttribute("fitToPage",1))),
                new XElement(S+"dimension",new XAttribute("ref","A1:"+end+last)),
                new XElement(S+"sheetViews",new XElement(S+"sheetView",new XAttribute("workbookViewId",0),new XAttribute("showGridLines",0),new XElement(S+"pane",new XAttribute("ySplit",header),new XAttribute("topLeftCell","A"+(header+1)),new XAttribute("activePane","bottomLeft"),new XAttribute("state","frozen")))),
                new XElement(S+"sheetFormatPr",new XAttribute("defaultRowHeight",24)),widths,data,
                merges.HasElements ? merges : null,
                new XElement(S+"pageMargins",new XAttribute("left",.3),new XAttribute("right",.3),new XAttribute("top",.5),new XAttribute("bottom",.5),new XAttribute("header",.2),new XAttribute("footer",.2)),
                new XElement(S+"pageSetup",new XAttribute("paperSize",9),new XAttribute("orientation","landscape"),new XAttribute("fitToWidth",1),new XAttribute("fitToHeight",0)),
                new XElement(S+"headerFooter",new XElement(S+"oddFooter","&LSCADA AMR&C"+Clean(report.Name).Replace("&","&&")+"&RTrang &P / &N")),
                new XElement(S+"tableParts",new XAttribute("count",1),new XElement(S+"tablePart",new XAttribute(R+"id","table"))));
            Put(zip,"xl/worksheets/sheet"+id+".xml",sheet);
            Put(zip,"xl/worksheets/_rels/sheet"+id+".xml.rels",new XElement(P+"Relationships",new XElement(P+"Relationship",new XAttribute("Id","table"),new XAttribute("Type",R.NamespaceName+"/table"),new XAttribute("Target","../tables/table"+id+".xml"))));
            var cols=new XElement(S+"tableColumns",new XAttribute("count",columns));for(int c=0;c<columns;c++)cols.Add(new XElement(S+"tableColumn",new XAttribute("id",c+1),new XAttribute("name",report.Headers[c])));
            // Màu xen hàng đã gán trực tiếp vào ô để các trình đọc/in đều hiển thị như nhau.
            Put(zip,"xl/tables/table"+id+".xml",new XElement(S+"table",new XAttribute("id",id),new XAttribute("name","Report"+id),new XAttribute("displayName","Report"+id),new XAttribute("ref",range),new XAttribute("totalsRowShown",0),new XElement(S+"autoFilter",new XAttribute("ref",range)),cols,new XElement(S+"tableStyleInfo",new XAttribute("name","TableStyleMedium4"),new XAttribute("showFirstColumn",0),new XAttribute("showLastColumn",0),new XAttribute("showRowStripes",0),new XAttribute("showColumnStripes",0))));
            type("/xl/tables/table"+id+".xml","application/vnd.openxmlformats-officedocument.spreadsheetml.table+xml");
        }
        // Khối C · Bảng style dùng chung: bốn kiểu dữ liệu × hai màu hàng, rồi tiêu đề/trạng thái.
        // Tất cả đều căn giữa hai chiều, tự xuống dòng; chỉ phần bảng có đủ bốn cạnh viền.
        static XElement Styles()
        {
            Func<string,string,bool,bool,XElement> font=(size,color,bold,italic)=>new XElement(S+"font",new XElement(S+"sz",new XAttribute("val",size)),new XElement(S+"color",new XAttribute("rgb",color)),new XElement(S+"name",new XAttribute("val","Calibri")),bold ? new XElement(S+"b") : null,italic ? new XElement(S+"i") : null);
            Func<string,XElement> fill=color=>new XElement(S+"fill",new XElement(S+"patternFill",new XAttribute("patternType","solid"),new XElement(S+"fgColor",new XAttribute("rgb",color)),new XElement(S+"bgColor",new XAttribute("indexed",64))));
            Func<int,int,int,int,XElement> xf=(f,bg,fmt,border)=>new XElement(S+"xf",new XAttribute("numFmtId",fmt),new XAttribute("fontId",f),new XAttribute("fillId",bg),new XAttribute("borderId",border),new XAttribute("xfId",0),new XAttribute("applyFont",1),new XAttribute("applyFill",1),new XAttribute("applyBorder",1),new XAttribute("applyAlignment",1),new XAttribute("applyNumberFormat",1),new XElement(S+"alignment",new XAttribute("horizontal","center"),new XAttribute("vertical","center"),new XAttribute("wrapText",1)));
            var normal=new XElement(S+"xf",new XAttribute("numFmtId",0),new XAttribute("fontId",0),new XAttribute("fillId",0),new XAttribute("borderId",0),new XAttribute("xfId",0));
            var formats=new XElement(S+"cellXfs",new XAttribute("count",22),normal);
            for(int stripe=0;stripe<2;stripe++)foreach(int fmt in new[]{167,164,165,166})formats.Add(xf(0,stripe==0 ? 9 : 2,fmt,1));
            formats.Add(xf(1,0,0,0),xf(0,3,0,0),xf(2,0,0,0),xf(2,0,0,0),xf(3,4,0,1),xf(2,3,0,0),xf(4,0,0,0),xf(5,5,0,1),xf(6,6,0,1),xf(7,7,0,1),xf(8,8,0,1));
            formats.Add(xf(0,9,168,1),xf(0,2,168,1));
            return new XElement(S+"styleSheet",
                new XElement(S+"numFmts",new XAttribute("count",5),
                    new XElement(S+"numFmt",new XAttribute("numFmtId",164),new XAttribute("formatCode","dd/mm/yyyy hh:mm:ss")),
                    new XElement(S+"numFmt",new XAttribute("numFmtId",165),new XAttribute("formatCode","0.0\" s MP\"")),
                    new XElement(S+"numFmt",new XAttribute("numFmtId",166),new XAttribute("formatCode","[m]:ss")),
                    new XElement(S+"numFmt",new XAttribute("numFmtId",167),new XAttribute("formatCode","#,##0")),
                    new XElement(S+"numFmt",new XAttribute("numFmtId",168),new XAttribute("formatCode","#,##0.00"))),
                new XElement(S+"fonts",new XAttribute("count",9),font("11","FF243B32",false,false),font("20","FF204B3B",true,false),font("12","FF204B3B",true,false),font("11","FFFFFFFF",true,false),font("10","FF617569",false,true),font("11","FF21643C",true,false),font("11","FF9B6400",true,false),font("11","FF25577E",true,false),font("11","FFAA3030",true,false)),
                new XElement(S+"fills",new XAttribute("count",10),new XElement(S+"fill",new XElement(S+"patternFill",new XAttribute("patternType","none"))),new XElement(S+"fill",new XElement(S+"patternFill",new XAttribute("patternType","gray125"))),fill("FFF0F7EE"),fill("FFE2EFDA"),fill("FF346653"),fill("FFE2F0D9"),fill("FFFFF2CC"),fill("FFDDEBF7"),fill("FFFCE4D6"),fill("FFFFFFFF")),
                new XElement(S+"borders",new XAttribute("count",2),new XElement(S+"border",new XElement(S+"left"),new XElement(S+"right"),new XElement(S+"top"),new XElement(S+"bottom"),new XElement(S+"diagonal")),
                    new XElement(S+"border",new[]{"left","right","top","bottom"}.Select(side=>new XElement(S+side,new XAttribute("style","thin"),new XElement(S+"color",new XAttribute("rgb","FFB7C9BF")))),new XElement(S+"diagonal"))),
                new XElement(S+"cellStyleXfs",new XAttribute("count",1),new XElement(S+"xf",new XAttribute("numFmtId",0),new XAttribute("fontId",0),new XAttribute("fillId",0),new XAttribute("borderId",0))),formats,
                new XElement(S+"cellStyles",new XAttribute("count",1),new XElement(S+"cellStyle",new XAttribute("name","Normal"),new XAttribute("xfId",0),new XAttribute("builtinId",0))));
        }
    }
    #endregion
}
