#!/usr/bin/bash

# grep 'visible="1"' mainbody.mlp  > mainbody.convex-list.txt
# meshlab `sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt`
# meshlab `head -20 mainbody.convex-list.txt | sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//'`
# meshlab `head -20 mainbody.convex-list.txt |tail -10 | sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//'`
# meshlab `tail -20 mainbody.convex-list.txt | sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//'`
# meshlab `tail -20 mainbody.convex-list.txt | head -10 | sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//'`
# sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt
# grep 'visible="1"' mainbody.mlp  > mainbody.convex-list.txt
# meshlab `sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt`
# grep 'visible="1"' mainbody.mlp  > mainbody.convex-list.txt
# meshlab `sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt`


MainParts=(`sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt`)
# meshlab `sed -e 's/^.*filename="//' -e 's/" visible="1">.*$//' mainbody.convex-list.txt`
# MainPartsのconvex hullを作るときには、さらに 064, 082, 087, 096を取り除く
# 残りのパーツは meshlab `./mainbody.convex-list.sh`

i=1000
while [ $i -le 1101 ]; do
    TestFname=convex_`echo $i | sed -e 's/^.//'`.ply
    Find=0
    for mp in "${MainParts[@]}"; do
	if [ "$mp" = "$TestFname" ]; then
	    Find=1
	    break
	fi
    done
    if [ $Find -eq 0 ]; then
	echo "$TestFname"
    fi
    i=$(($i+1))
done
