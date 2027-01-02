// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2026 Dipfun
// Exercise the map's actual snapshot handler without the map or aircraft database.
'use strict';
const assert = require('assert').strict;
const fs = require('fs');
const vm = require('vm');
const context = {};
vm.runInNewContext(fs.readFileSync('public_html/planeObject.js', 'utf8'), context);
const plane = Object.create(context.PlaneObject.prototype);
const snapshot = { messages: 2, seen: 0 };

plane.updateData(1, { ...snapshot, altitude: 'ground' });
assert.equal(plane.altitude, 'ground');
plane.updateData(2, snapshot); // Airborne HAE only, no barometric altitude in JSON
assert.equal(plane.altitude, null);
plane.updateData(3, { ...snapshot, altitude: 0 });
assert.equal(plane.altitude, 0);
plane.updateData(4, { ...snapshot, altitude: 10500 });
plane.updateData(5, snapshot);
assert.equal(plane.altitude, 10500);
console.log('PASS: ground clears on HAE-only takeoff, numeric altitude survives omissions');
