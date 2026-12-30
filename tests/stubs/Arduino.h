#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#ifndef PSTR
#define PSTR(s) (s)
#endif

#ifndef SERIAL_8N1
#define SERIAL_8N1 0
#endif

#ifndef SERIAL_8E2
#define SERIAL_8E2 1
#endif

#ifndef PI
#define PI 3.14159265358979323846
#endif

#ifndef HIGH
#define HIGH 1
#endif

#ifndef LOW
#define LOW 0
#endif

#ifndef INPUT
#define INPUT 0
#endif

#ifndef OUTPUT
#define OUTPUT 1
#endif

class Print
{
public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t*, size_t) = 0;
};

class Stream : public Print
{
public:
  ~Stream() override = default;
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
  virtual void flush() = 0;
};
