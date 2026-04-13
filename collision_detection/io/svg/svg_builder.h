#pragma once

#include <string>
#include <string_view>
#include <vector>
#include <utility>
#include <charconv>
#include <system_error>
#include <stdexcept>
#include <ostream>
#include <memory>
// =========================
// Minimal SVG Builders
// =========================

struct Data
{
    std::string d;

    static void append_float(std::string& s, float v)
    {
        char buf[32];
        auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), v);
        if (ec != std::errc()) [[unlikely]]
            throw std::runtime_error("float conversion failed");
        s.append(buf, ptr);
    }

    Data& move_to(float x, float y)
    {
        d += "M ";
        append_float(d, x);
        d += ' ';
        append_float(d, y);
        return *this;
    }

    Data& line_to(float x, float y)
    {
        d += "L ";
        append_float(d, x);
        d += ' ';
        append_float(d, y);
        return *this;
    }

    Data& close()
    {
        d += "Z";
        return *this;
    }
};

// Base class to handle attributes
template <typename T>
struct Element {
    std::vector<std::pair<std::string, std::string>> attrs;

    T& set(std::string_view key, std::string_view value) {
        attrs.emplace_back(key, value);
        return static_cast<T&>(*this);
    }

    T& set(std::string&& key, std::string&& value) {
        attrs.emplace_back(std::move(key), std::move(value));
        return static_cast<T&>(*this);
    }

    T& set(std::string key, float value) {
        char buf[32];
        auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), value);
        if (ec != std::errc()) [[unlikely]]
            throw std::runtime_error("float conversion failed");
        attrs.emplace_back(std::move(key), std::string(buf, ptr));
        return static_cast<T&>(*this);
    }
};

struct Path : public Element<Path> {
    Path& set_data(const Data& data) {
        return set("d", data.d);
    }

    Path& set_data(Data&& data) {
        return set("d", std::move(data.d));
    }
};

struct CircleSVG : public Element<CircleSVG> {
};

using Attr = std::pair<std::string, std::string>;
struct SvgElement
{
    std::string tag;
    std::vector<Attr> attrs;
    std::vector<SvgElement> children;
    std::string text; // optional (for <text>, <title>, etc.)

    SvgElement(std::string t) : tag(std::move(t))
    {
        attrs.reserve(8);
        children.reserve(5);
    }

    template <typename K, typename V>
    requires (!std::is_arithmetic_v<std::decay_t<V>>)
    inline SvgElement& set(K&& key, V&& value)
    {
        attrs.emplace_back(std::forward<K>(key),
            std::forward<V>(value));
        return *this;
    }

    SvgElement& set(std::string_view key, float value)
    {
        char buf[32];
        auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), value);
        if (ec != std::errc()) [[unlikely]]
            throw std::runtime_error("float conversion failed");
        attrs.emplace_back(key, std::string(buf, ptr));
        return *this;
    }

    SvgElement& add(SvgElement&& child)
    {
        children.push_back(std::move(child));
        return *this;
    }

    SvgElement& add(const SvgElement& child)
    {
        children.push_back(child);
        return *this;
    }

    SvgElement& add_attrs(std::vector<Attr>&& a) {
        attrs = std::move(a);
        return *this;
    }
    SvgElement& add_attrs(const std::vector<Attr>& a) {
        attrs = a;
        return *this;
    }
};

inline SvgElement to_svg(Path&& p) {
    return SvgElement("path").add_attrs(std::move(p.attrs));
}

inline SvgElement to_svg(const Path& p) {
    return SvgElement("path").add_attrs(p.attrs);
}

inline SvgElement to_svg(CircleSVG&& c)
{
    return SvgElement("circle").add_attrs(std::move(c.attrs));
}

//struct Group : public SvgElement
//{
//    Group() : SvgElement("g") {}
//};

inline void write_svg(const SvgElement& el, std::string& out)
{
    if (out.capacity() < out.size() + 128) {
        out.reserve(out.size() + 1024);
    }
    out.push_back('<');
    out.append(el.tag);

    for (const auto& [k, v] : el.attrs)
    {
        out.push_back(' ');
        out.append(k);
        out.append("=\"", 2);
        out.append(v);
        out.push_back('\"');
    }

    if (el.children.empty() && el.text.empty())
    {
        out.append("/>", 2);
        return;
    }

    out.push_back('>');

    if (!el.text.empty())
        out.append(el.text);

    for (const auto& c : el.children)
        write_svg(c, out);

    out.append("</", 2);
    out.append(el.tag);
    out.push_back('>');
}

struct Document
{
    SvgElement root;

    Document() : root("svg")
    {
        root.set("xmlns", "http://www.w3.org/2000/svg");
    }

    Document& set(std::string_view key, std::string_view value)
    {
        root.set(key, value);
        return *this;
    }

    Document& add(SvgElement&& el)
    {
        root.add(std::move(el));
        return *this;
    }

    std::string to_string() const
    {
        std::string out;
        out.reserve(4096); // avoid realloc
        write_svg(root, out);
        return out;
    }
};

struct Definitions : public SvgElement
{
    Definitions() : SvgElement("defs") {}
};

struct Title : public SvgElement
{
    Title(std::string t) : SvgElement("title")
    {
        text = std::move(t);
    }
};

struct Use : public SvgElement
{
    Use() : SvgElement("use") {}
};



//only "better" if you are writing a file so large it doesn't fit in RAM
inline void write_svg_stream(const SvgElement& el, std::ostream& os)
{
    os.put('<');
    os.write(el.tag.data(), el.tag.size());

    for (const auto& [k, v] : el.attrs)
    {
        os.put(' ');
        os.write(k.data(), k.size());
        os.write("=\"", 2);
        os.write(v.data(), v.size());
        os.put('"');
    }

    if (el.children.empty() && el.text.empty())
    {
        os.write("/>", 2);
        return;
    }

    os.put('>');

    if (!el.text.empty())
        os.write(el.text.data(), el.text.size());

    for (const auto& c : el.children)
        write_svg_stream(c, os);

    os.write("</", 2);
    os.write(el.tag.data(), el.tag.size());
    os.put('>');
}
//to use: #include <fstream>
//
//std::ofstream file("layout.svg");
//write_svg_stream(doc.root, file);

//Avoids stack overflow for extremely deep trees(thousands of levels)
inline void write_svg_iterative(const SvgElement& root, std::string& out)
{
    struct Frame {
        const SvgElement* el;
        size_t child_index;
    };

    std::vector<Frame> stack;
    stack.reserve(64);
    stack.push_back({ &root, 0 });

    while (!stack.empty())
    {
        auto& f = stack.back();
        const SvgElement& el = *f.el;

        if (f.child_index == 0)
        {
            out.push_back('<');
            out.append(el.tag);

            for (const auto& [k, v] : el.attrs)
            {
                out.push_back(' ');
                out.append(k);
                out.append("=\"");
                out.append(v);
                out.push_back('"');
            }

            if (el.children.empty() && el.text.empty())
            {
                out.append("/>");
                stack.pop_back();
                continue;
            }

            out.push_back('>');

            if (!el.text.empty())
                out.append(el.text);
        }

        if (f.child_index < el.children.size())
        {
            const auto& child = el.children[f.child_index++];
            stack.push_back({ &child, 0 });
        }
        else
        {
            out.append("</");
            out.append(el.tag);
            out.push_back('>');
            stack.pop_back();
        }
    }
}

