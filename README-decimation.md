# 各リンクのdecimationのパラメータ

1. `gripper_base.STL`:  
   `BLENDER_VOXEL_SIZE=0.006`
1. `link{7,8}.STL`:  
   default (`BLENDER_VOXEL_SIZE=0.005`)
1. `link{1,2,3,4,5,6}.STL`:  
   `BLENDER_VOXEL_SIZE=0.010 BLENDER_DECIMATE_RATIO=0.1`

## コマンド例
```
for link in base_link link{1,2,3,4,5,6}; do
	BLENDER_VOXEL_SIZE=0.010 BLENDER_DECIMATE_RATIO=0.1 blender \
		-b -P "$ScriptDir"/blender_decimate.py -- \
		--input "$link".STL --output "$link".out/
done
```
