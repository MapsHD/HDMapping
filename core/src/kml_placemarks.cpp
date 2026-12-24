#include <pch/pch.h>

#include <Core/kml_placemarks.h>

#include <cctype>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>

// Only stb_image's zlib inflater is used here (KMZ entries are raw DEFLATE). Static, so it can't clash with the
// stb_image copy built into raylib.
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-function"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include <stb_image.h>
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace kml
{
    namespace
    {
        std::string trim(const std::string& s)
        {
            size_t b = 0;
            size_t e = s.size();
            while (b < e && std::isspace(static_cast<unsigned char>(s[b])))
                ++b;
            while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
                --e;
            return s.substr(b, e - b);
        }

        // Text content of an element: strips a CDATA wrapper and decodes the predefined XML entities.
        std::string decode_text(std::string s)
        {
            s = trim(s);
            if (s.rfind("<![CDATA[", 0) == 0 && s.size() >= 12 && s.compare(s.size() - 3, 3, "]]>") == 0)
                return trim(s.substr(9, s.size() - 12));

            static const std::pair<const char*, const char*> entities[] = {
                { "&lt;", "<" }, { "&gt;", ">" }, { "&quot;", "\"" }, { "&apos;", "'" }, { "&amp;", "&" }
            };
            for (const auto& [from, to] : entities)
            {
                size_t pos = 0;
                while ((pos = s.find(from, pos)) != std::string::npos)
                {
                    s.replace(pos, std::strlen(from), to);
                    pos += std::strlen(to);
                }
            }
            return s;
        }

        // Finds the start tag <tag> or <tag ...> (not <tagOther>) in [from, to). Returns npos if absent.
        size_t find_start_tag(const std::string& xml, const std::string& tag, size_t from, size_t to)
        {
            const std::string open = "<" + tag;
            size_t pos = from;
            while ((pos = xml.find(open, pos)) != std::string::npos && pos < to)
            {
                const size_t after = pos + open.size();
                if (after < xml.size() && (xml[after] == '>' || xml[after] == '/' || std::isspace(static_cast<unsigned char>(xml[after]))))
                    return pos;
                pos = after;
            }
            return std::string::npos;
        }

        // Text between <tag ...> and </tag> inside [from, to), searching from `from`.
        std::optional<std::string> element_text(const std::string& xml, const std::string& tag, size_t from, size_t to)
        {
            const size_t start = find_start_tag(xml, tag, from, to);
            if (start == std::string::npos)
                return std::nullopt;
            const size_t gt = xml.find('>', start);
            if (gt == std::string::npos || gt >= to || xml[gt - 1] == '/')
                return std::nullopt;
            const size_t end = xml.find("</" + tag + ">", gt);
            if (end == std::string::npos || end > to)
                return std::nullopt;
            return decode_text(xml.substr(gt + 1, end - gt - 1));
        }

        // Value of the "<p>Remarks: ...</p>" line in the HTML description of a SW Maps export. Empty if absent.
        std::string swmaps_remarks(const std::string& description)
        {
            const std::string key = "<p>Remarks:";
            const size_t start = description.find(key);
            if (start == std::string::npos)
                return "";
            const size_t value = start + key.size();
            const size_t end = description.find("</p>", value);
            return end == std::string::npos ? "" : decode_text(description.substr(value, end - value));
        }

        uint16_t read_u16(const std::vector<unsigned char>& b, size_t pos)
        {
            return static_cast<uint16_t>(b[pos] | (b[pos + 1] << 8));
        }

        uint32_t read_u32(const std::vector<unsigned char>& b, size_t pos)
        {
            return static_cast<uint32_t>(b[pos]) | (static_cast<uint32_t>(b[pos + 1]) << 8) | (static_cast<uint32_t>(b[pos + 2]) << 16) |
                (static_cast<uint32_t>(b[pos + 3]) << 24);
        }

        bool ends_with_kml(const std::string& name)
        {
            if (name.size() < 4)
                return false;
            std::string ext = name.substr(name.size() - 4);
            std::transform(
                ext.begin(),
                ext.end(),
                ext.begin(),
                [](unsigned char c)
                {
                    return static_cast<char>(std::tolower(c));
                });
            return ext == ".kml";
        }
    } // namespace

    std::vector<PointPlacemark> parse_point_placemarks(const std::string& kml_text)
    {
        std::vector<PointPlacemark> result;
        size_t pos = 0;
        while ((pos = find_start_tag(kml_text, "Placemark", pos, kml_text.size())) != std::string::npos)
        {
            const size_t end = kml_text.find("</Placemark>", pos);
            if (end == std::string::npos)
                break;

            const size_t point = find_start_tag(kml_text, "Point", pos, end);
            if (point != std::string::npos)
            {
                const auto coordinates = element_text(kml_text, "coordinates", point, end);
                if (coordinates)
                {
                    // First "lon,lat[,alt]" tuple.
                    std::string tuple = *coordinates;
                    const size_t ws = tuple.find_first_of(" \t\r\n");
                    if (ws != std::string::npos)
                        tuple = tuple.substr(0, ws);
                    std::replace(tuple.begin(), tuple.end(), ',', ' ');
                    std::istringstream iss(tuple);
                    iss.imbue(std::locale::classic());

                    PointPlacemark p;
                    if (iss >> p.longitude_deg >> p.latitude_deg)
                    {
                        if (!(iss >> p.altitude_m))
                            p.altitude_m = 0.0;
                        // The Placemark's own <name> and <description> come before its geometry.
                        p.name = element_text(kml_text, "name", pos, point).value_or("");
                        p.remarks = swmaps_remarks(element_text(kml_text, "description", pos, point).value_or(""));
                        result.push_back(p);
                    }
                }
            }
            pos = end;
        }
        return result;
    }

    std::optional<std::string> extract_kml_from_kmz(const std::vector<unsigned char>& kmz_bytes)
    {
        // End of central directory record: 22 bytes plus an optional comment of up to 64 KiB.
        constexpr uint32_t eocd_signature = 0x06054b50;
        constexpr uint32_t central_signature = 0x02014b50;
        constexpr uint32_t local_signature = 0x04034b50;
        if (kmz_bytes.size() < 22)
            return std::nullopt;

        size_t eocd = std::string::npos;
        const size_t lowest = kmz_bytes.size() >= 22 + 0xFFFF ? kmz_bytes.size() - 22 - 0xFFFF : 0;
        for (size_t i = kmz_bytes.size() - 22 + 1; i-- > lowest;)
        {
            if (read_u32(kmz_bytes, i) == eocd_signature)
            {
                eocd = i;
                break;
            }
        }
        if (eocd == std::string::npos)
            return std::nullopt;

        const uint16_t entries = read_u16(kmz_bytes, eocd + 10);
        size_t cd = read_u32(kmz_bytes, eocd + 16);

        struct Entry
        {
            std::string name;
            uint16_t method;
            uint32_t compressed_size;
            uint32_t uncompressed_size;
            uint32_t local_offset;
        };
        std::optional<Entry> chosen;
        for (uint16_t i = 0; i < entries; ++i)
        {
            if (cd + 46 > kmz_bytes.size() || read_u32(kmz_bytes, cd) != central_signature)
                return std::nullopt;
            Entry e;
            e.method = read_u16(kmz_bytes, cd + 10);
            e.compressed_size = read_u32(kmz_bytes, cd + 20);
            e.uncompressed_size = read_u32(kmz_bytes, cd + 24);
            const uint16_t name_len = read_u16(kmz_bytes, cd + 28);
            const uint16_t extra_len = read_u16(kmz_bytes, cd + 30);
            const uint16_t comment_len = read_u16(kmz_bytes, cd + 32);
            e.local_offset = read_u32(kmz_bytes, cd + 42);
            if (cd + 46 + name_len > kmz_bytes.size())
                return std::nullopt;
            e.name.assign(reinterpret_cast<const char*>(kmz_bytes.data() + cd + 46), name_len);
            cd += 46 + name_len + extra_len + comment_len;

            if (e.name == "doc.kml")
            {
                chosen = e;
                break;
            }
            if (!chosen && ends_with_kml(e.name))
                chosen = e;
        }
        if (!chosen)
            return std::nullopt;

        const size_t local = chosen->local_offset;
        if (local + 30 > kmz_bytes.size() || read_u32(kmz_bytes, local) != local_signature)
            return std::nullopt;
        const size_t data = local + 30 + read_u16(kmz_bytes, local + 26) + read_u16(kmz_bytes, local + 28);
        if (data + chosen->compressed_size > kmz_bytes.size())
            return std::nullopt;
        const char* compressed = reinterpret_cast<const char*>(kmz_bytes.data() + data);

        if (chosen->method == 0)
            return std::string(compressed, chosen->compressed_size);
        if (chosen->method == 8)
        {
            int out_len = 0;
            char* out = stbi_zlib_decode_noheader_malloc(compressed, static_cast<int>(chosen->compressed_size), &out_len);
            if (!out)
                return std::nullopt;
            std::string text(out, static_cast<size_t>(out_len));
            STBI_FREE(out);
            return text;
        }
        return std::nullopt; // unsupported compression method
    }

    std::optional<std::vector<PointPlacemark>> load_point_placemarks(const std::filesystem::path& path)
    {
        std::ifstream file(path, std::ios::binary);
        if (!file.good())
            return std::nullopt;
        std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

        // A KMZ is a zip archive ("PK" signature); anything else is read as KML text.
        if (bytes.size() >= 2 && bytes[0] == 'P' && bytes[1] == 'K')
        {
            const auto kml_text = extract_kml_from_kmz(bytes);
            if (!kml_text)
                return std::nullopt;
            return parse_point_placemarks(*kml_text);
        }
        return parse_point_placemarks(std::string(bytes.begin(), bytes.end()));
    }
} // namespace kml
