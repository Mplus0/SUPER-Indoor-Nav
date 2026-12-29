from pathlib import Path
import bpy, sys
scene=bpy.context.scene
args=sys.argv[sys.argv.index('--')+1:]
scene.render.resolution_percentage=int(args[0])
scene.cycles.samples=int(args[1])
for name in args[2:]:
    scene.camera=bpy.data.objects[name]
    for key in ('zhiyi_ground','zhiyi_foliage'):
        bpy.data.objects[key].hide_render=(name=='plan')
    scene.render.filepath=str(Path(__file__).resolve().parents[1]/'previews'/('indoor_'+name+'.png'))
    bpy.ops.render.render(write_still=True)
