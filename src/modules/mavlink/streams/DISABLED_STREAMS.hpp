/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#ifndef DISABLED_STREAMS_HPP
#define DISABLED_STREAMS_HPP

// Keep these MAVLink streams unregistered so their effective send rate is 0 Hz.
#define MAVLINK_DISABLE_STREAM_ALTITUDE 1
#define MAVLINK_DISABLE_STREAM_CAMERA_IMAGE_CAPTURED 1
#define MAVLINK_DISABLE_STREAM_GIMBAL_DEVICE_ATTITUDE_STATUS 1
#define MAVLINK_DISABLE_STREAM_GIMBAL_DEVICE_SET_ATTITUDE 1
#define MAVLINK_DISABLE_STREAM_GIMBAL_MANAGER_STATUS 1
#define MAVLINK_DISABLE_STREAM_GLOBAL_POSITION_INT 1
#define MAVLINK_DISABLE_STREAM_GPS2_RAW 1
#define MAVLINK_DISABLE_STREAM_GPS_GLOBAL_ORIGIN 1
#define MAVLINK_DISABLE_STREAM_GPS_RAW_INT 1
#define MAVLINK_DISABLE_STREAM_GPS_STATUS 1
#define MAVLINK_DISABLE_STREAM_MOUNT_ORIENTATION 1

#endif // DISABLED_STREAMS_HPP
