#ifndef NUCLEUS_SPU_SYSTEM_H
#define NUCLEUS_SPU_SYSTEM_H

#include <nucleus/result.hpp>

namespace nucleus {

// sysSpuInitialize(6, 0), once per process: SpuJobs and Audio both need it, in either order.
Result initSpuSystem();

} // namespace nucleus

#endif
