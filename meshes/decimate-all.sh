for link in link{1,2,3,4,5,6}; do
    VOXEL_SIZE=0.005 blender --background \
		     --python "$ScriptDir"/blender_decimate.py -- \
		     --input "$link".STL --output "$link".out/;
done
# meshlabがそのままではWaylandで動かない。
# alias meshlab='QT_QPA_PLATFORM=xcb meshlab'
# alias meshlabserver='QT_QPA_PLATFORM=xcb meshlabserver'
