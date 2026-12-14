// Copyright 2026 Sflare. All rights reserved.

#include "hipnuc_imu/at_query.hpp"

namespace hipnuc_driver
{

void AtQuery::begin()
{
  active_ = true;
  done_ = false;
  line_.clear();
  text_.clear();
}

void AtQuery::end()
{
  active_ = false;
  line_.clear();
}

void AtQuery::feed(uint8_t byte)
{
  if (!active_ || done_) {
    return;
  }

  const char ch = static_cast<char>(byte);

  if (ch == '\n') {
    // End of a line: strip CR, keep everything that is not the prompt.
    if (!line_.empty() && line_.back() == '\r') {
      line_.pop_back();
    }
    if (!line_.empty() && line_.front() != '>') {
      text_ += line_;
      text_ += ' ';
    }
    line_.clear();
    return;
  }

  line_ += ch;

  // "OK" terminates the response. It can arrive without a trailing newline.
  if (line_.size() >= 2 && line_.compare(line_.size() - 2, 2, "OK") == 0) {
    done_ = true;
    line_.clear();
  }
}

}  // namespace hipnuc_driver
