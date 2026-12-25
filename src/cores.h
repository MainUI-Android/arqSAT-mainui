/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

// The cores this process may run on: the machine's, or fewer when it's kept to some of them (taskset, a
// container, a frontend that picks its cores). The threads are sized by it; the picture and sound aren't
// changed by it.
int usableCores(void);
