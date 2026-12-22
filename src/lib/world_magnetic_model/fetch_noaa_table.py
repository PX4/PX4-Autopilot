#!/usr/bin/env python3
############################################################################
#
#   Copyright (c) 2020-2024 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

import json
import numpy
import os
import sys
import urllib.parse
import urllib.request

SAMPLING_RES = 10
SAMPLING_MIN_LAT = -90
SAMPLING_MAX_LAT = 90
SAMPLING_MIN_LON = -180
SAMPLING_MAX_LON = 180

header = """/****************************************************************************
 *
 *   Copyright (c) 2020-2024 PX4 Development Team. All rights reserved.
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
"""

# Register at https://www.ngdc.noaa.gov/geomag/CalcSurvey.shtml and export the key of the
# magnetic field component grid calculator as NOAA_API_KEY in the shell running the build.
# From the repo root:
#   cmake --build build/px4_sitl_default --target world_magnetic_model_update
#   cmake --build build/px4_sitl_default --target world_magnetic_model_tests_update
# .github/workflows/world_magnetic_model_update.yml runs both every January.
key = sys.argv[1] if len(sys.argv) > 1 else os.getenv("NOAA_API_KEY")
if not key:
    sys.exit("Set NOAA_API_KEY or pass the NOAA key as the first argument.")

print(header)

print('#include <stdint.h>\n')

LAT_DIM=int((SAMPLING_MAX_LAT-SAMPLING_MIN_LAT)/SAMPLING_RES)+1
LON_DIM=int((SAMPLING_MAX_LON-SAMPLING_MIN_LON)/SAMPLING_RES)+1

print('static constexpr float SAMPLING_RES = {}'.format(SAMPLING_RES) + ';')
print('static constexpr float SAMPLING_MIN_LAT = {}'.format(SAMPLING_MIN_LAT) + ';')
print('static constexpr float SAMPLING_MAX_LAT = {}'.format(SAMPLING_MAX_LAT) + ';')
print('static constexpr float SAMPLING_MIN_LON = {}'.format(SAMPLING_MIN_LON) + ';')
print('static constexpr float SAMPLING_MAX_LON = {}'.format(SAMPLING_MAX_LON) + ';')
print('')
print('static constexpr int LAT_DIM = {}'.format(LAT_DIM) + ';')
print('static constexpr int LON_DIM = {}'.format(LON_DIM) + ';')
print('\n')

print('// *INDENT-OFF*\n\n\n')



def fetch_grid(component):
    """Whole lookup grid of one magnetic field component."""
    params = urllib.parse.urlencode({'key': key, 'model': 'WMM', 'magneticComponent': component, 'resultFormat': 'json',
        'lat1': SAMPLING_MIN_LAT, 'lat2': SAMPLING_MAX_LAT, 'latStepSize': SAMPLING_RES,
        'lon1': SAMPLING_MIN_LON, 'lon2': SAMPLING_MAX_LON, 'lonStepSize': SAMPLING_RES})
    return json.loads(urllib.request.urlopen("https://www.ngdc.noaa.gov/geomag-web/calculators/calculateIgrfgrid?" + params).read())


def print_wmm_table(key_name, component, units_str):
    data = fetch_grid(component)
    grid = {(round(p['latitude']), round(p['longitude'])): p for p in data['result']}
    latitudes = range(SAMPLING_MIN_LAT, SAMPLING_MAX_LAT+1, SAMPLING_RES)
    longitudes = range(SAMPLING_MIN_LON, SAMPLING_MAX_LON+1, SAMPLING_RES)
    values = numpy.array([[grid[(lat, lon)][key_name] for lon in longitudes] for lat in latitudes])

    value_min_lat, value_min_lon = numpy.unravel_index(numpy.argmin(values), values.shape)
    value_max_lat, value_max_lon = numpy.unravel_index(numpy.argmax(values), values.shape)
    value_min = values.min()
    value_max = values.max()

    # scale the values to fit into int16_t
    value_scale = min(abs(numpy.iinfo(numpy.int16).max) / abs(value_max), abs(numpy.iinfo(numpy.int16).min) / abs(value_min))

    # print the table
    print('// Magnetic {} data in {:.4g} {}'.format(key_name, 1.0 / value_scale, units_str))
    print('// Model: {},'.format(data['model']))
    print('// Version: {},'.format(data['version']))
    print('// Date: {},'.format(data['result'][0]['date']))
    print('static constexpr const int16_t {}_table[{}][{}]'.format(key_name, LAT_DIM, LON_DIM) + " {")
    print('\t//    LONGITUDE: ' + ''.join('{0:6d},'.format(lon) for lon in longitudes))

    for row, lat in zip(values, latitudes):
        # boz_warning: black out zone or the caution zone around it, as defined by the WMM military specification
        blackout_zone = any('boz_warning' in grid[(lat, lon)] for lon in longitudes)
        print('\t/* LAT: {0:3d} */ {{ {1} }},{2}'.format(lat, ''.join('{0:6d},'.format(int(round(v * value_scale))) for v in row),
              ' // WARNING! black out zone' if blackout_zone else ''))

    print("};")

    print('static constexpr float WMM_{}_SCALE_TO_{} = {:.9g}f;'.format(key_name.upper(), units_str.upper(), 1.0 / value_scale))
    print('static constexpr float WMM_{}_MIN_{} = {:.1f}f; // latitude: {:.0f}, longitude: {:.0f}'.format(key_name.upper(), units_str.upper(), value_min, latitudes[value_min_lat], longitudes[value_min_lon]))
    print('static constexpr float WMM_{}_MAX_{} = {:.1f}f; // latitude: {:.0f}, longitude: {:.0f}'.format(key_name.upper(), units_str.upper(), value_max, latitudes[value_max_lat], longitudes[value_max_lon]))


print_wmm_table('declination', 'd', 'degrees')
print('\n')
print_wmm_table('inclination', 'i', 'degrees')
print('\n')
print_wmm_table('totalintensity', 'f', 'nanoTesla')
