// tools/yaml.hpp — 轻量 YAML 子集解析器
//
// 支持本项目配置所需的语法：
//   - 注释 "# ..."
//   - 嵌套映射（缩进）
//   - 行内数组 [1, 2, 3]
//   - 块数组
//       - 1
//       - 2
//   - 单/双引号字符串
//   - bool / int / double / string
// 不支持锚点、多行字符串、序列中嵌套 mapping 等高级语法。
#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <cstddef>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/logger.hpp"

namespace tools
{
class YamlError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class YamlParser;

class Yaml
{
public:
  enum class Type
  {
    null,
    scalar,
    sequence,
    mapping
  };

  Yaml() = default;

  static Yaml parse(const std::string & text, const std::string & source = "<string>");

  Type type() const;
  bool is_null() const;
  bool has(const std::string & key) const;
  std::size_t size() const;

  const Yaml & operator[](const std::string & key) const;
  const Yaml & operator[](std::size_t index) const;

  template <typename T>
  T as() const
  {
    static_assert(sizeof(T) == 0, "Yaml::as<T>() 不支持该类型");
    return T{};
  }

private:
  struct Node;

  explicit Yaml(std::shared_ptr<Node> node);

  std::shared_ptr<Node> node_;
  friend class YamlParser;
};

struct Yaml::Node
{
  Type type = Type::null;
  std::string scalar;
  std::map<std::string, Yaml> mapping;
  std::vector<Yaml> sequence;
  int line = 0;
};

// 支持的类型（定义在 yaml.cpp）
template <>
std::string Yaml::as<std::string>() const;
template <>
bool Yaml::as<bool>() const;
template <>
int Yaml::as<int>() const;
template <>
std::size_t Yaml::as<std::size_t>() const;
template <>
double Yaml::as<double>() const;
template <>
float Yaml::as<float>() const;
template <>
std::vector<int> Yaml::as<std::vector<int>>() const;
template <>
std::vector<double> Yaml::as<std::vector<double>>() const;
template <>
std::vector<std::string> Yaml::as<std::vector<std::string>>() const;

Yaml load(const std::string & path);

template <typename T>
T read(const Yaml & yaml, const std::string & key)
{
  if (!yaml.has(key)) {
    logger()->error("[YAML] key '{}' not found", key);
    std::exit(1);
  }
  try {
    return yaml[key].as<T>();
  } catch (const std::exception & e) {
    logger()->error("[YAML] failed to read '{}': {}", key, e.what());
    std::exit(1);
  }
}

template <typename T>
T read(const Yaml & yaml, const std::string & key, const T & fallback)
{
  if (!yaml.has(key)) return fallback;
  try {
    return yaml[key].as<T>();
  } catch (const std::exception & e) {
    logger()->warn("[YAML] failed to read '{}' ({}), use default", key, e.what());
    return fallback;
  }
}
}  // namespace tools

#endif  // TOOLS__YAML_HPP
