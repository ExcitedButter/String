#!/bin/bash
# stage.sh : copy the clips that index.html shows from the scenes' out/ and out_ablation/ folders into this folder
# (SCENE/FILE <- ../SCENE/out/FILE, ablation/SCENE/FILE <- ../SCENE/out_ablation/FILE). The page is then this folder as it is.
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); A=$H/..
for s in $(grep -o 'src="[^"]*\.\(mp4\|wav\)"' $H/index.html | cut -d'"' -f2 | sort -u); do mkdir -p $H/$(dirname $s); cp $A/$(dirname $s)/out/$(basename $s) $H/$s; done
grep -o 'data-scene="[a-z0-9_]*" data-base="[A-Za-z0-9_]*"' $H/index.html | sed 's/data-scene="\([^"]*\)" data-base="\([^"]*\)"/\1 \2/' | while read sc b; do
  mkdir -p $H/ablation/$sc; for v in mute mono swap; do cp $A/$sc/out_ablation/${b}_$v.mp4 $H/ablation/$sc/; done; done
echo "staged $(find $H -name '*.mp4' -o -name '*.wav' | wc -l) media files"
