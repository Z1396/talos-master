#pragma once

#include "shm_layout.hpp"
#include "primitive/shared_triple_buffer_ops.hpp"

namespace talos::chiral::ipc {

template <typename BufferType, typename SlotType>
using TripleBufferOps = talos::primitive::SharedTripleBufferOps<BufferType, SlotType>;

}  // namespace talos::chiral::ipc
