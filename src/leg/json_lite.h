#ifndef LEGS_SINGLE_JSON_LITE_H
#define LEGS_SINGLE_JSON_LITE_H

#include <string>
#include <utility>
#include <vector>

namespace legs_single {

/**
 * @file json_lite.h
 * @brief 极简只读 JSON 解析器。
 *
 * 只为读取本目录的参数文档服务，因此刻意保持小体量：不引入任何第三方库
 * （工程里也没有 nlohmann / rapidjson），不做流式解析，不做序列化。
 *
 * 相对标准 JSON 有三点放宽，目的是让参数文档可以像 C++ 源码一样写注释：
 *   - 允许行注释（双斜杠）与块注释（斜杠加星号的形式）；
 *   - 允许对象与数组尾部多一个逗号；
 *   - 允许文件开头带 UTF-8 BOM。
 */
class JsonValue {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Type type = Type::Null;
    bool bool_value = false;
    double number_value = 0.0;
    std::string string_value;
    std::vector<JsonValue> array_value;
    std::vector<std::pair<std::string, JsonValue>> object_value;

    bool isNull() const { return type == Type::Null; }
    bool isBool() const { return type == Type::Bool; }
    bool isNumber() const { return type == Type::Number; }
    bool isString() const { return type == Type::String; }
    bool isArray() const { return type == Type::Array; }
    bool isObject() const { return type == Type::Object; }

    /// 对象成员查找；不是对象或没有该键时返回 nullptr。
    const JsonValue* find(const std::string& key) const;

    /// 类型名，用于拼装可读的报错信息。
    const char* typeName() const;
};

/// 解析文本。失败时抛 std::runtime_error，消息里带 `<origin>:<行号>`。
JsonValue parseJson(const std::string& text, const std::string& origin);

/// 读文件并解析（文件不存在或解析失败都抛 std::runtime_error）。
JsonValue loadJsonFile(const std::string& path);

} // namespace legs_single

#endif // LEGS_SINGLE_JSON_LITE_H