// Copyright 2024 FZI Forschungszentrum Informatik
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*!\file phase_estimator.cpp
 *
 * \author  Robert Wilbrandt wilbrandt@fzi.de
 * \date    2024-09-30
 */
#include "kuka_rsi_driver/phase_estimator.h"

#include <numbers>
#include <numeric>

namespace kuka_rsi_driver {

PhaseEstimator::PhaseEstimator()
  : m_last_packet{}
  , m_last_write{}
  , m_filter_buf{15}
  , m_last_estimate{}
{
}

void PhaseEstimator::signalWrite(std::chrono::steady_clock::time_point time)
{
  ++m_last_write.count;
  m_last_write.time = time;
}

void PhaseEstimator::signalPacket(std::chrono::steady_clock::time_point time)
{
  // Without recent commands there is no phase to estimate, so start counting from this packet. This
  // includes startup, where no command has been written yet.
  if (time - m_last_write.time > std::chrono::milliseconds{50})
  {
    m_last_packet      = SignalRecord{0, time};
    m_last_write.count = 0;
    m_filter_buf.clear();
    return;
  }

  const auto since_last_packet =
    std::chrono::duration_cast<std::chrono::nanoseconds>(time - m_last_packet.time).count();
  const auto since_last_write =
    std::chrono::duration_cast<std::chrono::nanoseconds>(time - m_last_write.time).count();

  const auto local_phase =
    (static_cast<double>(since_last_write) / static_cast<double>(since_last_packet));
  const auto offset = static_cast<std::ptrdiff_t>(m_last_write.count) -
                      static_cast<std::ptrdiff_t>(m_last_packet.count) - 1;

  // A new write adds one to the offset and subtracts one from the local phase, so their sum doesn't
  // wrap and can be averaged directly
  m_filter_buf.push_front(static_cast<double>(offset) + local_phase);
  const auto filter_sum = std::accumulate(m_filter_buf.cbegin(), m_filter_buf.cend(), 0.0);

  // Convert back to the phase relative to the newest command
  m_last_estimate.phase =
    filter_sum / static_cast<double>(m_filter_buf.size()) - static_cast<double>(offset);
  m_last_estimate.offset = offset;

  // Bookkeeping
  ++m_last_packet.count;
  m_last_packet.time = time;
}

PhaseEstimator::Estimate PhaseEstimator::estimate() const
{
  return m_last_estimate;
}

} // namespace kuka_rsi_driver
