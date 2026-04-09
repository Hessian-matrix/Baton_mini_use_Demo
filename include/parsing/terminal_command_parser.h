#pragma once

#include <stdint.h>

#include <string>
#include <vector>

namespace baton_mini_use_demo {

enum class TerminalCommandType {
  Ahead = 0,
  Back = 1,
  Left = 2,
  Right = 3,
};

struct TerminalCommand {
  TerminalCommandType type;
  double value;
  uint64_t seq;
};

struct TerminalCommandSequence {
  uint64_t seq;
  std::string raw_line;
  std::vector<TerminalCommand> commands;
};

const char* terminalCommandName(TerminalCommandType type);
const char* terminalCommandUnit(TerminalCommandType type);
std::string terminalCommandText(const TerminalCommand& cmd);
std::string terminalCommandSequenceText(const TerminalCommandSequence& cmd_sequence);

bool parseTerminalCommandLine(const std::string& line,
                              uint64_t seq,
                              TerminalCommandSequence& out_sequence,
                              std::string& err_msg);

}  // namespace baton_mini_use_demo
