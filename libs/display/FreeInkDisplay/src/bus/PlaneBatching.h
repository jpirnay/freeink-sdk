#pragma once

// TEST ONLY, not for a product branch: lets one build send planes either way, so the batched writes can be compared
// with the row-by-row ones on the same panel. Written with no plane on its way (the host holds its display lock).

namespace freeink {
inline bool batchPlaneWrites = true;
}  // namespace freeink
