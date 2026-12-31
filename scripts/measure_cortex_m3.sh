#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

exec bash "$(dirname "$0")/measure_cortex_m.sh" m3 "$@"
