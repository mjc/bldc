/*
	Copyright 2026 VESC Contributors

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#ifndef BATT_SOC_H_
#define BATT_SOC_H_

#include "datatypes.h"

float batt_soc_ocv_to_soc(BATTERY_TYPE type, float v_cell);
float batt_soc_voltage_level(BATTERY_TYPE type, int cells, float si_battery_ah,
		float v_in, float *wh_left);

#endif /* BATT_SOC_H_ */
