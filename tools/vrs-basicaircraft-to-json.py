#!/usr/bin/env python3
# Modified for dump1090-sdrplay-enhanced on 2026-12-25 (AI-assisted development, maintained by Dipfun). See README.md and LICENSE.

#
# Converts a Virtual Radar Server BasicAircraftLookup.sqb database
# into a bunch of json files suitable for use by the webmap
#

import json
import os
import sqlite3
import sys
from contextlib import closing


def extract(dbfile, todir, blocklimit, debug):
    ac_count = 0
    block_count = 0

    blocks = {}
    for i in range(16):
        blocks['%01X' % i] = {}

    print('Reading', dbfile, file=sys.stderr)
    with closing(sqlite3.connect(dbfile)) as db:
        with closing(db.execute('SELECT a.Icao, a.Registration, m.Icao FROM Aircraft a, Model m WHERE a.ModelID = m.ModelID')) as c:
            for icao24, reg, icaotype in c:
                bkey = icao24[0:1].upper()
                dkey = icao24[1:].upper()
                blocks[bkey][dkey] = {}
                if reg:
                    blocks[bkey][dkey]['r'] = reg
                if icaotype:
                    blocks[bkey][dkey]['t'] = icaotype
                ac_count += 1
    print('Read', ac_count, 'aircraft', file=sys.stderr)

    print('Writing blocks:', end=' ', file=sys.stderr)

    os.makedirs(todir, exist_ok=True)
    queue = sorted(blocks.keys())
    while queue:
        bkey = queue.pop(0)

        blockdata = blocks[bkey]
        if len(blockdata) > blocklimit:
            if debug:
                print('Splitting block', bkey, 'with', len(blockdata), 'entries..', end=' ', file=sys.stderr)

            # split all children out
            children = {}
            for dkey, entry in blockdata.items():
                new_bkey = bkey + dkey[0]
                new_dkey = dkey[1:]

                if new_bkey not in children:
                    children[new_bkey] = {}
                children[new_bkey][new_dkey] = entry

            # look for small children we can retain in the parent, to
            # reduce the total number of files needed. This reduces the
            # number of blocks needed from 150 to 61
            blockdata = {}
            children = sorted(children.items(), key=lambda x: len(x[1]))
            retained = 1

            while children and len(children[0][1]) + retained < blocklimit:
                # move this child back to the parent
                c_bkey, c_entries = children.pop(0)
                for c_dkey, entry in c_entries.items():
                    blockdata[c_bkey[-1] + c_dkey] = entry
                    retained += 1

            if debug:
                print(len(children), 'children created,', len(blockdata), 'entries retained in parent', file=sys.stderr)
            children = sorted(children, key=lambda x: x[0])
            blockdata['children'] = [x[0] for x in children]
            blocks[bkey] = blockdata
            for c_bkey, c_entries in children:
                blocks[c_bkey] = c_entries
                queue.append(c_bkey)

        path = os.path.join(todir, bkey + '.json')
        if debug:
            print('Writing', len(blockdata), 'entries to', path, file=sys.stderr)
        else:
            print(bkey, end=' ', file=sys.stderr)
        block_count += 1
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(obj=blockdata, fp=f, check_circular=False, separators=(',', ':'), sort_keys=True)

    print('done.', file=sys.stderr)
    print('Wrote', block_count, 'blocks', file=sys.stderr)


if __name__ == '__main__':
    if len(sys.argv) < 3:
        print('Syntax: %s <path to BasicAircraftLookup.sqb> <path to DB dir>' % sys.argv[0], file=sys.stderr)
        sys.exit(1)
    else:
        extract(sys.argv[1], sys.argv[2], 1000, False)
        sys.exit(0)
