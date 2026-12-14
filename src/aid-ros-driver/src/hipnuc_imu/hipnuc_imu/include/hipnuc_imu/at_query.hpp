// Copyright 2026 Sflare. All rights reserved.
//
// Line-oriented AT response parser.
//
// Before the rework this logic lived inline in the read thread while a service
// callback cleared and appended to the same buffers from the executor thread.
// The parser now owns the buffers outright and is only ever touched by the
// thread that owns the serial descriptor.

#ifndef HIPNUC_IMU__AT_QUERY_HPP_
#define HIPNUC_IMU__AT_QUERY_HPP_

#include <cstdint>
#include <string>

namespace hipnuc_driver
{

class AtQuery
{
public:
  /// Start a new response window. Discards any previous state.
  void begin();

  /// End the window. Safe to call when not active.
  void end();

  bool active() const {return active_;}

  /// Feed one received byte. Only the owning thread may call this.
  void feed(uint8_t byte);

  /// True once the terminator ("OK") has been seen.
  bool done() const {return done_;}

  const std::string & text() const {return text_;}

private:
  bool active_{false};
  bool done_{false};
  std::string line_;
  std::string text_;
};

}  // namespace hipnuc_driver

#endif  // HIPNUC_IMU__AT_QUERY_HPP_
