/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used
 *    to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 ****************************************************************************/

/**
 * Legacy pressure sensor count
 *
 * This parameter is retained for compatibility with the source driver. The
 * linked experimental implementation always polls all eight channels and does
 * not use this value.
 *
 * @reboot_required true
 * @min 0
 * @max 8
 * @group DiffPressure
 */
PARAM_DEFINE_INT32(DIFFPRSR_NUM, 8);
