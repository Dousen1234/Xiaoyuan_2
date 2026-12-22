#include "json_lite.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace legs_single {

const JsonValue* JsonValue::find(const std::string& key) const {
    if (type != Type::Object)
        return nullptr;
    for (const auto& entry : object_value) {
        if (entry.first == key)
            return &entry.second;
    }
    return nullptr;
}

const char* JsonValue::typeName() const {
    switch (type) {
    case Type::Null:
        return "null";
    case Type::Bool:
        return "bool";
    case Type::Number:
        return "number";
    case Type::String:
        return "string";
    case Type::Array:
        return "array";
    case Type::Object:
        return "object";
    }
    return "unknown";
}

namespace {

/// 递归下降解析器。只读、无异常安全的资源，因此实现非常直白。
class Parser {
public:
    Parser(const std::string& text, std::string origin)
        : text_(text), origin_(std::move(origin)) {}

    JsonValue parseDocument() {
        skipBom();
        skipSpaceAndComments();
        JsonValue value = parseValue();
        skipSpaceAndComments();
        if (pos_ != text_.size())
            fail("文档结束后存在多余内容");
        return value;
    }

private:
    const std::string& text_;
    std::string origin_;
    std::size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& message) const {
        // 行号按已消费的换行数统计，报错时人眼可直接跳到该行。
        std::size_t line = 1;
        for (std::size_t i = 0; i < pos_ && i < text_.size(); ++i) {
            if (text_[i] == '\n')
                ++line;
        }
        throw std::runtime_error(origin_ + ":" + std::to_string(line) + ": " + message);
    }

    void skipBom() {
        if (text_.size() >= 3 && static_cast<unsigned char>(text_[0]) == 0xEF &&
            static_cast<unsigned char>(text_[1]) == 0xBB &&
            static_cast<unsigned char>(text_[2]) == 0xBF) {
            pos_ = 3;
        }
    }

    bool atEnd() const { return pos_ >= text_.size(); }

    char peek() const { return atEnd() ? '\0' : text_[pos_]; }

    void skipSpaceAndComments() {
        while (!atEnd()) {
            const char c = text_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else if (c == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '/') {
                while (!atEnd() && text_[pos_] != '\n')
                    ++pos_;
            } else if (c == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '*') {
                pos_ += 2;
                bool closed = false;
                while (!atEnd()) {
                    if (text_[pos_] == '*' && pos_ + 1 < text_.size() &&
                        text_[pos_ + 1] == '/') {
                        pos_ += 2;
                        closed = true;
                        break;
                    }
                    ++pos_;
                }
                if (!closed)
                    fail("块注释未闭合");
            } else {
                return;
            }
        }
    }

    JsonValue parseValue() {
        if (atEnd())
            fail("期待一个值，但已到文件末尾");
        const char c = peek();
        switch (c) {
        case '{':
            return parseObject();
        case '[':
            return parseArray();
        case '"': {
            JsonValue v;
            v.type = JsonValue::Type::String;
            v.string_value = parseString();
            return v;
        }
        case 't':
        case 'f':
            return parseBool();
        case 'n':
            return parseNull();
        default:
            return parseNumber();
        }
    }

    void expect(char expected) {
        if (peek() != expected)
            fail(std::string("期待 '") + expected + "'，实际是 '" +
                 (atEnd() ? std::string("<EOF>") : std::string(1, peek())) + "'");
        ++pos_;
    }

    JsonValue parseObject() {
        JsonValue v;
        v.type = JsonValue::Type::Object;
        expect('{');
        skipSpaceAndComments();
        if (peek() == '}') {
            ++pos_;
            return v;
        }
        while (true) {
            skipSpaceAndComments();
            if (peek() != '"')
                fail("对象的键必须是字符串");
            std::string key = parseString();
            skipSpaceAndComments();
            expect(':');
            skipSpaceAndComments();
            JsonValue child = parseValue();
            v.object_value.emplace_back(std::move(key), std::move(child));
            skipSpaceAndComments();
            if (peek() == ',') {
                ++pos_;
                skipSpaceAndComments();
                if (peek() == '}') { // 允许尾部逗号
                    ++pos_;
                    return v;
                }
                continue;
            }
            expect('}');
            return v;
        }
    }

    JsonValue parseArray() {
        JsonValue v;
        v.type = JsonValue::Type::Array;
        expect('[');
        skipSpaceAndComments();
        if (peek() == ']') {
            ++pos_;
            return v;
        }
        while (true) {
            skipSpaceAndComments();
            v.array_value.push_back(parseValue());
            skipSpaceAndComments();
            if (peek() == ',') {
                ++pos_;
                skipSpaceAndComments();
                if (peek() == ']') { // 允许尾部逗号
                    ++pos_;
                    return v;
                }
                continue;
            }
            expect(']');
            return v;
        }
    }

    static void appendUtf8(std::string& out, unsigned code) {
        if (code < 0x80) {
            out.push_back(static_cast<char>(code));
        } else if (code < 0x800) {
            out.push_back(static_cast<char>(0xC0 | (code >> 6)));
            out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
        } else if (code < 0x10000) {
            out.push_back(static_cast<char>(0xE0 | (code >> 12)));
            out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (code >> 18)));
            out.push_back(static_cast<char>(0x80 | ((code >> 12) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
        }
    }

    unsigned parseHex4() {
        if (pos_ + 4 > text_.size())
            fail("\\u 转义不足 4 位十六进制");
        unsigned value = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = text_[pos_++];
            value <<= 4;
            if (c >= '0' && c <= '9')
                value |= static_cast<unsigned>(c - '0');
            else if (c >= 'a' && c <= 'f')
                value |= static_cast<unsigned>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F')
                value |= static_cast<unsigned>(c - 'A' + 10);
            else
                fail("\\u 转义含非十六进制字符");
        }
        return value;
    }

    std::string parseString() {
        expect('"');
        std::string out;
        while (true) {
            if (atEnd())
                fail("字符串未闭合");
            const char c = text_[pos_++];
            if (c == '"')
                return out;
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (atEnd())
                fail("转义符后已到文件末尾");
            const char esc = text_[pos_++];
            switch (esc) {
            case '"':
                out.push_back('"');
                break;
            case '\\':
                out.push_back('\\');
                break;
            case '/':
                out.push_back('/');
                break;
            case 'b':
                out.push_back('\b');
                break;
            case 'f':
                out.push_back('\f');
                break;
            case 'n':
                out.push_back('\n');
                break;
            case 'r':
                out.push_back('\r');
                break;
            case 't':
                out.push_back('\t');
                break;
            case 'u': {
                unsigned code = parseHex4();
                // 代理对：高位 0xD800~0xDBFF 后面必须再跟一个 \uDC00~\uDFFF。
                if (code >= 0xD800 && code <= 0xDBFF && pos_ + 1 < text_.size() &&
                    text_[pos_] == '\\' && text_[pos_ + 1] == 'u') {
                    pos_ += 2;
                    const unsigned low = parseHex4();
                    if (low >= 0xDC00 && low <= 0xDFFF) {
                        code = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
                    } else {
                        appendUtf8(out, code);
                        code = low;
                    }
                }
                appendUtf8(out, code);
                break;
            }
            default:
                fail(std::string("不支持的转义：\\") + esc);
            }
        }
    }

    JsonValue parseBool() {
        JsonValue v;
        v.type = JsonValue::Type::Bool;
        if (text_.compare(pos_, 4, "true") == 0) {
            v.bool_value = true;
            pos_ += 4;
        } else if (text_.compare(pos_, 5, "false") == 0) {
            v.bool_value = false;
            pos_ += 5;
        } else {
            fail("无法识别的字面量（期待 true/false）");
        }
        return v;
    }

    JsonValue parseNull() {
        if (text_.compare(pos_, 4, "null") != 0)
            fail("无法识别的字面量（期待 null）");
        pos_ += 4;
        return JsonValue{};
    }

    JsonValue parseNumber() {
        const std::size_t start = pos_;
        if (peek() == '-' || peek() == '+')
            ++pos_;
        bool digits = false;
        while (!atEnd() && text_[pos_] >= '0' && text_[pos_] <= '9') {
            ++pos_;
            digits = true;
        }
        if (!atEnd() && text_[pos_] == '.') {
            ++pos_;
            while (!atEnd() && text_[pos_] >= '0' && text_[pos_] <= '9') {
                ++pos_;
                digits = true;
            }
        }
        if (digits && !atEnd() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
            ++pos_;
            if (!atEnd() && (text_[pos_] == '-' || text_[pos_] == '+'))
                ++pos_;
            while (!atEnd() && text_[pos_] >= '0' && text_[pos_] <= '9')
                ++pos_;
        }
        if (!digits)
            fail("期待数字，遇到无法识别的字符");
        const std::string token = text_.substr(start, pos_ - start);
        double value = 0.0;
        try {
            value = std::stod(token);
        } catch (const std::exception&) {
            fail("数值无法解析：" + token);
        }
        if (!std::isfinite(value))
            fail("数值不是有限值：" + token);
        JsonValue v;
        v.type = JsonValue::Type::Number;
        v.number_value = value;
        return v;
    }
};

} // namespace

JsonValue parseJson(const std::string& text, const std::string& origin) {
    Parser parser(text, origin);
    return parser.parseDocument();
}

JsonValue loadJsonFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("无法打开参数文档：" + path);
    std::ostringstream buffer;
    buffer << in.rdbuf();
    return parseJson(buffer.str(), path);
}

} // namespace legs_single