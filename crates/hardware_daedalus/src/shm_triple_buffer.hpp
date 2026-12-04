#pragma once

#include "shm_layout.hpp"
#include "primitive/shared_triple_buffer_ops.hpp"

namespace ipc {

template <typename BufferType, typename SlotType>
using TripleBufferOps = talos::primitive::SharedTripleBufferOps<BufferType, SlotType>;

using ImageOps = TripleBufferOps<ImageTripleBuffer, ImageMeta>;
using PoseOps  = TripleBufferOps<PoseTripleBuffer, PoseMeta>;
using GimbalOps = TripleBufferOps<GimbalTripleBuffer, GimbalCmd>;

}  // namespace ipc
