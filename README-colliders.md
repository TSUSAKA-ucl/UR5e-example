
Waylandを使用している場合 meshlabはそのままでは動作しなかったため
```
export QT_QPA_PLATFORM=xcb
```
さらに、CoACDのexecutableの場所も定義する
```
export CoACDMain=~/Downloads/CoACD/build/main 
```
必要ならばblender(ver.3.6)の場所も定義する

### finger7とfinger8のcollider

後述するとおり、finger7とfinger8には`link6`と`gripper_base`のcolliderはセットしない方針とする。
無駄に計算量が増えるだけのため。よって`link7`と`link8`のcolliderを作成するだけでよい
これらはデフォルトの解像度でdecimateすれば問題ない。さらに全てを1個の凸包にしてしまえば良い。
meshlabは、全て選択したままCtrl-Sで`link7_1`に(mlpを)saveしてmeshlab2convex.shをかけるだけ
```
cd finger7/meshes/
blender -b -P ../../s/blender_decimate.py -- --input link7.STL --output link7.out
../../s/coacd_decomp.sh link7.out/
for dd in link7.out/ ; do test -d "$dd" && ( cd $dd; meshlab output_parts/convex_*.ply; cd -); done
for dd in `ls link7.out/output_parts/*.mlp`; do
    cd `dirname $dd`;
    ../../../../s/meshlab2convex.sh `basename "$dd"`;
    cd -;
done
for dd in `ls *.out/output_parts/*.stl`; do
       meshlabserver -i "$dd" -o "${dd%.stl}.bbox.ply" -m sa;
done
```
これで`link7_1.bbox.ply`ができる。`link8_1.bbox.ply`も同様

### `gripper_base`用のcolliderについて

現PiPERのモデルでは、`base_link`から`link6`までがarmで、`link6`から
`finger7`(あるいは`finger8`)までがfingerにしてある。よって、fignerは
`link6`, `gripper_base`, `link7`という構成になっている。`link6`は薄い
フランジ1枚で形状的には無視することが可能だが、`gripper_base`は形状が
複雑で、このcolliderを両方の指側に入れると無駄な計算が増える。しかし、
幸いなことに`joint6_to_gripper_base`関節は`fixed`で`origin`は0とI。よっ
て無視することができるため、`gripper_base`のcolliderを`finger7`のディ
レクトリで作成して、それをarmの[`meshes`ディレクトリ](./meshes)にコピー
し`shapeLists.json`を編集してarmにcolliderとして付けることとする。

```
cd finger7/meshes/
BLENDER_VOXEL_SIZE=0.006 blender -b -P ../../s/blender_decimate.py -- --input gripper_base.STL --output gripper_base.out
../../s/coacd_decomp.sh gripper_base.out/
grep vertex gripper_base.out/output_parts/convex_00*.ply
meshlab gripper_base.out/output_parts/convex_00*.ply
```
ここで根元側の円柱とスライダー周辺の2個のconvexに分類する。
カレントディレクトリは`finger7/meshes/`。
```
for dd in `ls gripper_base.out/output_parts/*.mlp`; do
	cd `dirname $dd`;
	../../../../s/meshlab2convex.sh `basename "$dd"`;
	cd -;
done
```
ASCII PLYに変換する	
```
cd gripper_base.out/output_parts/
meshlabserver -i gripper_base_2.stl -o gripper_base_2.ply -m sa
meshlabserver -i gripper_base_1.stl -o gripper_base_1.ply -m sa
grep gripper_base_*.ply
```
アームのディレクトリに戻る
```
cd `git rev-parse --show-toplevel`
cd meshes
ln -s ../finger7/meshes/gripper_base.out/output_parts/gripper_base_*.bbox.ply .
../s/create_shapelist.sh *.bbox.ply > shapeLists.json
vi shapeLists.json
```
カンマに注意して編集する。`link6`のcolliderは無し、あるいは`gripper_base`を`link6`のcolliderにしても構わない。
