#include "parsing/terminal_command_parser.h"

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace baton_mini_use_demo {

namespace {

std::string trimCopy(const std::string& s) {
  size_t begin = 0;
  while (begin < s.size() && std::isspace(static_cast<unsigned char>(s[begin]))) {
    ++begin;
  }

  size_t end = s.size();
  while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
    --end;
  }
  return s.substr(begin, end - begin);
}

std::string lowerCopy(const std::string& s) {
  std::string out = s;
  std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return out;
}

bool endsWith(const std::string& s, const std::string& suffix) {
  if (suffix.size() > s.size()) {
    return false;
  }
  return s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool parseNumberWithSuffix(const std::string& token, const std::string& suffix, double& value) {
  if (!endsWith(token, suffix) || token.size() <= suffix.size()) {
    return false;
  }

  const std::string number_part = token.substr(0, token.size() - suffix.size());
  size_t idx = 0;
  try {
    value = std::stod(number_part, &idx);
  } catch (...) {
    return false;
  }
  return idx == number_part.size();
}

std::string trimTrailingZeros(const std::string& s) {
  std::string out = s;
  while (!out.empty() && out[out.size() - 1] == '0') {
    out.erase(out.size() - 1);
  }
  if (!out.empty() && out[out.size() - 1] == '.') {
    out.erase(out.size() - 1);
  }
  return out;
}

std::string formatCommandValue(double value) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << value;
  return trimTrailingZeros(oss.str());
}

bool parseCommandTokens(const std::vector<std::string>& tokens,
                        size_t offset,
                        uint64_t seq,
                        TerminalCommand& out_cmd,
                        size_t& consumed_tokens,
                        std::string& err_msg) {
  if (offset >= tokens.size()) {
    err_msg = "empty command segment";
    return false;
  }
  if (offset + 1 >= tokens.size()) {
    err_msg = "format should be: ahead 1m | back 1.5m | left 15deg | right 50deg";
    return false;
  }

  const std::string& keyword = tokens[offset];
  const bool is_linear = (keyword == "ahead" || keyword == "back");
  const bool is_rotation = (keyword == "left" || keyword == "right");
  if (!is_linear && !is_rotation) {
    err_msg = "unknown command keyword: " + keyword;
    return false;
  }
  const char* expected_suffix = is_linear ? "m" : "deg";

  std::string value_token = tokens[offset + 1];
  consumed_tokens = 2;

  double value = 0.0;
  if (!parseNumberWithSuffix(value_token, expected_suffix, value)) {
    if (offset + 2 >= tokens.size()) {
      err_msg = std::string(keyword) + " needs suffix '" + expected_suffix + "'";
      return false;
    }
    value_token += tokens[offset + 2];
    consumed_tokens = 3;
    if (!parseNumberWithSuffix(value_token, expected_suffix, value)) {
      err_msg = std::string(keyword) + " needs suffix '" + expected_suffix + "'";
      return false;
    }
  }

  if (keyword == "ahead") {
    out_cmd.type = TerminalCommandType::Ahead;
  } else if (keyword == "back") {
    out_cmd.type = TerminalCommandType::Back;
  } else if (keyword == "left") {
    out_cmd.type = TerminalCommandType::Left;
  } else if (keyword == "right") {
    out_cmd.type = TerminalCommandType::Right;
  } else {
    err_msg = "unknown command keyword: " + keyword;
    return false;
  }

  if (value <= 0.0) {
    err_msg = "value must be > 0";
    return false;
  }

  out_cmd.value = value;
  out_cmd.seq = seq;
  return true;
}

}  // namespace

const char* terminalCommandName(TerminalCommandType type) {
  switch (type) {
    case TerminalCommandType::Ahead:
      return "ahead";
    case TerminalCommandType::Back:
      return "back";
    case TerminalCommandType::Left:
      return "left";
    case TerminalCommandType::Right:
      return "right";
    default:
      return "unknown";
  }
}

const char* terminalCommandUnit(TerminalCommandType type) {
  switch (type) {
    case TerminalCommandType::Ahead:
    case TerminalCommandType::Back:
      return "m";
    case TerminalCommandType::Left:
    case TerminalCommandType::Right:
      return "deg";
    default:
      return "";
  }
}

std::string terminalCommandText(const TerminalCommand& cmd) {
  std::ostringstream oss;
  oss << terminalCommandName(cmd.type) << ' ' << formatCommandValue(cmd.value)
      << terminalCommandUnit(cmd.type);
  return oss.str();
}

std::string terminalCommandSequenceText(const TerminalCommandSequence& cmd_sequence) {
  std::ostringstream oss;
  for (size_t i = 0; i < cmd_sequence.commands.size(); ++i) {
    if (i > 0) {
      oss << " then ";
    }
    oss << terminalCommandText(cmd_sequence.commands[i]);
  }
  return oss.str();
}

bool parseTerminalCommandLine(const std::string& line,
                              uint64_t seq,
                              TerminalCommandSequence& out_sequence,
                              std::string& err_msg) {
  const std::string trimmed = trimCopy(line);
  if (trimmed.empty()) {
    err_msg = "empty command";
    return false;
  }

  const std::string lowered = lowerCopy(trimmed);
  std::istringstream iss(lowered);
  std::vector<std::string> tokens;
  std::string token;
  while (iss >> token) {
    tokens.push_back(token);
  }
  if (tokens.size() < 2) {
    err_msg = "format should be: ahead 1m | ahead 2m then right 90deg";
    return false;
  }

  out_sequence.seq = seq;
  out_sequence.raw_line = trimmed;
  out_sequence.commands.clear();

  size_t offset = 0;
  while (offset < tokens.size()) {
    TerminalCommand cmd;
    size_t consumed_tokens = 0;
    if (!parseCommandTokens(tokens, offset, seq, cmd, consumed_tokens, err_msg)) {
      return false;
    }
    out_sequence.commands.push_back(cmd);
    offset += consumed_tokens;
    if (offset >= tokens.size()) {
      break;
    }
    if (tokens[offset] != "then") {
      err_msg = "multiple commands must use 'then' to connect";
      return false;
    }
    ++offset;
    if (offset >= tokens.size()) {
      err_msg = "trailing 'then' is not allowed";
      return false;
    }
  }

  if (out_sequence.commands.empty()) {
    err_msg = "empty command";
    return false;
  }
  return true;
}

}  // namespace baton_mini_use_demo
