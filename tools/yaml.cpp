#include "tools/yaml.hpp"

#include <algorithm>
#include <cctype>
#include <cctype>
#include <cerrno>
#include <fstream>
#include <limits>
#include <sstream>
#include <utility>

namespace tools
{
namespace
{
std::string trim(const std::string & text)
{
  const auto begin = text.find_first_not_of(" \t");
  if (begin == std::string::npos) return {};
  const auto end = text.find_last_not_of(" \t");
  return text.substr(begin, end - begin + 1);
}

std::string lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return text;
}

std::string strip_comment(const std::string & line)
{
  bool in_single = false;
  bool in_double = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\'' && !in_double) {
      in_single = !in_single;
    } else if (c == '"' && !in_single) {
      in_double = !in_double;
    } else if (c == '#' && !in_single && !in_double) {
      if (i == 0 || line[i - 1] == ' ' || line[i - 1] == '\t') {
        return line.substr(0, i);
      }
    }
  }
  return line;
}

std::size_t find_mapping_colon(const std::string & text)
{
  bool in_single = false;
  bool in_double = false;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c == '\'' && !in_double) {
      in_single = !in_single;
    } else if (c == '"' && !in_single) {
      in_double = !in_double;
    } else if (c == ':' && !in_single && !in_double) {
      if (i + 1 == text.size() || text[i + 1] == ' ' || text[i + 1] == '\t') return i;
    }
  }
  return std::string::npos;
}

std::string unquote(const std::string & text)
{
  if (text.size() < 2) return text;
  const char quote = text.front();
  if ((quote != '\'' && quote != '"') || text.back() != quote) return text;

  std::string result;
  result.reserve(text.size() - 2);
  for (std::size_t i = 1; i + 1 < text.size(); ++i) {
    const char c = text[i];
    if (quote == '"' && c == '\\' && i + 2 < text.size()) {
      const char next = text[i + 1];
      if (next == '"' || next == '\\') {
        result.push_back(next);
        ++i;
        continue;
      }
      if (next == 'n') {
        result.push_back('\n');
        ++i;
        continue;
      }
      if (next == 't') {
        result.push_back('\t');
        ++i;
        continue;
      }
    }
    result.push_back(c);
  }
  return result;
}

double parse_double(const std::string & text)
{
  std::size_t index = 0;
  try {
    const double value = std::stod(text, &index);
    if (index != text.size()) throw std::invalid_argument("trailing characters");
    return value;
  } catch (const std::exception &) {
    throw YamlError("expected a floating point number, got '" + text + "'");
  }
}

long long parse_integer(const std::string & text)
{
  std::size_t index = 0;
  try {
    const long long value = std::stoll(text, &index, 10);
    if (index != text.size()) throw std::invalid_argument("trailing characters");
    return value;
  } catch (const std::exception &) {
    throw YamlError("expected an integer, got '" + text + "'");
  }
}

const Yaml & null_yaml()
{
  static const Yaml value;
  return value;
}
}  // namespace

class YamlParser
{
public:
  YamlParser(std::string text, std::string source)
  : text_(std::move(text)), source_(std::move(source))
  {
  }

  Yaml parse()
  {
    prepare_lines();
    if (lines_.empty()) return Yaml{};

    const int root_indent = lines_.front().indent;
    Yaml root = parse_block(root_indent);
    if (index_ != lines_.size()) {
      error(lines_[index_].number, "unexpected content");
    }
    return root;
  }

private:
  struct Line
  {
    int indent = 0;
    std::string content;
    int number = 0;
  };

  void prepare_lines()
  {
    std::istringstream stream(text_);
    std::string raw;
    int number = 0;

    while (std::getline(stream, raw)) {
      ++number;
      if (!raw.empty() && raw.back() == '\r') raw.pop_back();

      const std::string without_comment = strip_comment(raw);
      int indent = 0;
      std::size_t pos = 0;
      for (; pos < without_comment.size(); ++pos) {
        if (without_comment[pos] == ' ') {
          ++indent;
        } else if (without_comment[pos] == '\t') {
          error(number, "tab is not allowed for indentation");
        } else {
          break;
        }
      }

      const std::string content = trim(without_comment.substr(pos));
      if (content.empty()) continue;
      if (content == "---" || content == "...") continue;
      if (content.front() == '%') continue;

      lines_.push_back({indent, content, number});
    }
  }

  Yaml parse_block(int indent)
  {
    if (index_ >= lines_.size()) return Yaml{};
    if (lines_[index_].indent < indent) return Yaml{};
    if (lines_[index_].indent > indent) {
      error(lines_[index_].number, "unexpected indentation");
    }

    if (is_sequence_item(lines_[index_].content)) {
      return parse_sequence(indent);
    }
    return parse_mapping(indent);
  }

  static bool is_sequence_item(const std::string & content)
  {
    return content.size() == 1 ? content[0] == '-' : (content.size() > 1 && content[0] == '-' &&
                                                     std::isspace(static_cast<unsigned char>(content[1])));
  }

  Yaml parse_mapping(int indent)
  {
    auto node = std::make_shared<Yaml::Node>();
    node->type = Yaml::Type::mapping;
    node->line = lines_[index_].number;

    while (index_ < lines_.size()) {
      const Line & line = lines_[index_];
      if (line.indent < indent) break;
      if (line.indent > indent) error(line.number, "unexpected indentation");
      if (is_sequence_item(line.content)) {
        error(line.number, "cannot mix sequence and mapping at the same indentation");
      }

      const std::size_t colon = find_mapping_colon(line.content);
      if (colon == std::string::npos) {
        error(line.number, "expected 'key: value'");
      }

      const std::string key = trim(line.content.substr(0, colon));
      const std::string value_text = trim(line.content.substr(colon + 1));
      if (key.empty()) error(line.number, "empty mapping key");

      Yaml child;
      if (value_text.empty()) {
        ++index_;
        if (index_ < lines_.size() && lines_[index_].indent > indent) {
          child = parse_block(lines_[index_].indent);
        }
      } else {
        child = parse_inline_value(value_text, line.number);
        ++index_;
      }

      if (node->mapping.count(key) != 0) {
        error(line.number, "duplicate key '" + key + "'");
      }
      node->mapping.emplace(key, std::move(child));
    }

    return Yaml(node);
  }

  Yaml parse_sequence(int indent)
  {
    auto node = std::make_shared<Yaml::Node>();
    node->type = Yaml::Type::sequence;
    node->line = lines_[index_].number;

    while (index_ < lines_.size()) {
      const Line & line = lines_[index_];
      if (line.indent < indent) break;
      if (line.indent > indent) error(line.number, "unexpected indentation in sequence");
      if (!is_sequence_item(line.content)) break;

      const std::string rest = trim(line.content.substr(1));
      ++index_;

      Yaml child;
      if (rest.empty()) {
        if (index_ < lines_.size() && lines_[index_].indent > indent) {
          child = parse_block(lines_[index_].indent);
        }
      } else {
        child = parse_inline_value(rest, line.number);
      }
      node->sequence.emplace_back(std::move(child));
    }

    return Yaml(node);
  }

  Yaml parse_inline_value(const std::string & text, int line)
  {
    const std::string value = trim(text);
    if (value.empty()) return Yaml{};

    if (value.front() == '[') {
      if (value.back() != ']') error(line, "unterminated inline sequence");
      const std::string inner = trim(value.substr(1, value.size() - 2));
      auto node = std::make_shared<Yaml::Node>();
      node->type = Yaml::Type::sequence;
      node->line = line;
      if (inner.empty()) return Yaml(node);

      std::vector<std::string> items;
      std::string current;
      bool in_single = false;
      bool in_double = false;
      for (const char c : inner) {
        if (c == '\'' && !in_double) {
          in_single = !in_single;
          current.push_back(c);
        } else if (c == '"' && !in_single) {
          in_double = !in_double;
          current.push_back(c);
        } else if (c == ',' && !in_single && !in_double) {
          items.push_back(trim(current));
          current.clear();
        } else {
          current.push_back(c);
        }
      }
      if (in_single || in_double) error(line, "unterminated quote in inline sequence");
      items.push_back(trim(current));

      for (const auto & item : items) {
        if (item.empty()) error(line, "empty item in inline sequence");
        node->sequence.emplace_back(parse_inline_value(item, line));
      }
      return Yaml(node);
    }

    auto node = std::make_shared<Yaml::Node>();
    node->line = line;

    if (value.size() >= 2 &&
        ((value.front() == '"' && value.back() == '"') ||
         (value.front() == '\'' && value.back() == '\''))) {
      node->type = Yaml::Type::scalar;
      node->scalar = unquote(value);
      return Yaml(node);
    }

    const std::string lowered = lower(value);
    if (lowered == "null" || value == "~") {
      node->type = Yaml::Type::null;
      return Yaml(node);
    }

    node->type = Yaml::Type::scalar;
    node->scalar = value;
    return Yaml(node);
  }

  [[noreturn]] void error(int line, const std::string & message) const
  {
    throw YamlError(source_ + ":" + std::to_string(line) + ": " + message);
  }

  std::string text_;
  std::string source_;
  std::vector<Line> lines_;
  std::size_t index_ = 0;
};

Yaml::Yaml(std::shared_ptr<Node> node) : node_(std::move(node)) {}

Yaml Yaml::parse(const std::string & text, const std::string & source)
{
  return YamlParser(text, source).parse();
}

Yaml::Type Yaml::type() const { return node_ ? node_->type : Type::null; }

bool Yaml::is_null() const { return type() == Type::null; }

bool Yaml::has(const std::string & key) const
{
  return node_ && node_->type == Type::mapping && node_->mapping.count(key) != 0;
}

std::size_t Yaml::size() const
{
  if (!node_) return 0;
  if (node_->type == Type::mapping) return node_->mapping.size();
  if (node_->type == Type::sequence) return node_->sequence.size();
  return 0;
}

const Yaml & Yaml::operator[](const std::string & key) const
{
  if (!node_ || node_->type != Type::mapping) return null_yaml();
  const auto it = node_->mapping.find(key);
  return it == node_->mapping.end() ? null_yaml() : it->second;
}

const Yaml & Yaml::operator[](std::size_t index) const
{
  if (!node_ || node_->type != Type::sequence || index >= node_->sequence.size()) {
    return null_yaml();
  }
  return node_->sequence[index];
}

Yaml load(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
    logger()->error("[YAML] failed to open '{}'", path);
    std::exit(1);
  }

  std::ostringstream buffer;
  buffer << file.rdbuf();
  try {
    return Yaml::parse(buffer.str(), path);
  } catch (const YamlError & e) {
    logger()->error("[YAML] {}", e.what());
    std::exit(1);
  }
}

template <>
std::string Yaml::as<std::string>() const
{
  if (!node_ || node_->type != Type::scalar) {
    throw YamlError("expected a scalar string");
  }
  return node_->scalar;
}

template <>
bool Yaml::as<bool>() const
{
  if (!node_ || node_->type != Type::scalar) throw YamlError("expected a boolean");
  const std::string value = lower(trim(node_->scalar));
  if (value == "true" || value == "yes" || value == "1") return true;
  if (value == "false" || value == "no" || value == "0") return false;
  throw YamlError("expected a boolean, got '" + node_->scalar + "'");
}

template <>
int Yaml::as<int>() const
{
  if (!node_ || node_->type != Type::scalar) throw YamlError("expected an integer");
  const long long value = parse_integer(trim(node_->scalar));
  if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
    throw YamlError("integer out of range: " + node_->scalar);
  }
  return static_cast<int>(value);
}

template <>
std::size_t Yaml::as<std::size_t>() const
{
  if (!node_ || node_->type != Type::scalar) throw YamlError("expected an integer");
  std::size_t index = 0;
  try {
    const auto value = std::stoull(trim(node_->scalar), &index, 10);
    if (index != trim(node_->scalar).size()) throw std::invalid_argument("trailing");
    return static_cast<std::size_t>(value);
  } catch (const std::exception &) {
    throw YamlError("expected a non-negative integer, got '" + node_->scalar + "'");
  }
}

template <>
double Yaml::as<double>() const
{
  if (!node_ || node_->type != Type::scalar) throw YamlError("expected a number");
  return parse_double(trim(node_->scalar));
}

template <>
float Yaml::as<float>() const
{
  return static_cast<float>(as<double>());
}

template <>
std::vector<int> Yaml::as<std::vector<int>>() const
{
  if (!node_ || node_->type != Type::sequence) throw YamlError("expected a sequence");
  std::vector<int> result;
  result.reserve(node_->sequence.size());
  for (const auto & item : node_->sequence) result.push_back(item.as<int>());
  return result;
}

template <>
std::vector<double> Yaml::as<std::vector<double>>() const
{
  if (!node_ || node_->type != Type::sequence) throw YamlError("expected a sequence");
  std::vector<double> result;
  result.reserve(node_->sequence.size());
  for (const auto & item : node_->sequence) result.push_back(item.as<double>());
  return result;
}

template <>
std::vector<std::string> Yaml::as<std::vector<std::string>>() const
{
  if (!node_ || node_->type != Type::sequence) throw YamlError("expected a sequence");
  std::vector<std::string> result;
  result.reserve(node_->sequence.size());
  for (const auto & item : node_->sequence) result.push_back(item.as<std::string>());
  return result;
}
}  // namespace tools
