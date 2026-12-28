// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint part of an incoming snapshot's structural check.

#ifndef MAUL2D_SRC_SNAPSHOT_JOINTS_H
#define MAUL2D_SRC_SNAPSHOT_JOINTS_H

#include "state_block.h"
#include "world_internal.h"

#include <stdbool.h>

// True when every live joint of the block joins two live bodies, holds in
// each field its kind uses a value the kind can have, and in every other the
// bits its create left there.
M2_NODISCARD bool m2SnapshotCheckJoints(const m2World* world, const m2StateBlock* in);

#endif // MAUL2D_SRC_SNAPSHOT_JOINTS_H
