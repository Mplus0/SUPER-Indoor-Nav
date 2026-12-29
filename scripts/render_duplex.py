from pathlib import Path
import bpy, sys
scene=bpy.context.scene
args=sys.argv[sys.argv.index('--')+1:]
scene.render.resolution_percentage=int(args[0])
scene.cycles.samples=int(args[1])
for name in args[2:]:
    scene.camera=bpy.data.objects[name]
    scene.view_settings.exposure={'outside':-.84,'terrace':-.65,'exit':.0}.get(name,.96)
    for key in ('zhiyi_ground','zhiyi_foliage'):
        bpy.data.objects[key].hide_render=(name in ('upper','lower'))
    scene.render.filepath=str(Path(__file__).resolve().parents[1]/'previews'/('duplex_'+name+'.png'))
    bpy.ops.render.render(write_still=True)
