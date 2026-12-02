#!/bin/sh
# The car sketch keeps copies of catcher's camera and fit headers; they must stay the same.
cd "$(dirname "$0")/../firmware" || exit 1
ok=0
for f in cameras.h stereo_fit.h; do
  if ! tail -n +3 "car/$f" | cmp -s - "catcher/$f"; then echo "car/$f differs from catcher/$f"; ok=1; fi
done
[ $ok = 0 ] && echo "copies match"
exit $ok
