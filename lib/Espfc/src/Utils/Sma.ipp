#pragma once

#include <algorithm>
#include "Utils/Sma.hpp"

namespace Espfc {

namespace Utils {

template<typename SampleType, size_t MaxSize>
Sma<SampleType, MaxSize>::Sma(): _sum{}, _idx(0), _count(MaxSize), _inv_count(1.f)
{
  begin(MaxSize);
}

template<typename SampleType, size_t MaxSize>
void Sma<SampleType, MaxSize>::begin(size_t count)
{
  _count = std::min(count, MaxSize);
  _inv_count = (_count > 0) ? (1.f / static_cast<float>(_count)) : 1.f;
  _idx = 0;
  _sum = SampleType{};
  for (size_t i = 0; i < MaxSize; ++i)
  {
    _samples[i] = SampleType{};
  }
}

template<typename SampleType, size_t MaxSize>
SampleType Sma<SampleType, MaxSize>::update(const SampleType& input)
{
  if(_count > 1)
  {
    _sum -= _samples[_idx];
    _sum += input;
    _samples[_idx] = input;
    if (++_idx >= _count) _idx = 0;
    return _sum * _inv_count;
  }
  return input;
}

}

}
