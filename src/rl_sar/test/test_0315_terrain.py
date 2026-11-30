"""Generate all presets in a temporary project and load them with the deployed MuJoCo binary."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import terrain_generator as terrain

with tempfile.TemporaryDirectory() as directory:
    terrain.PROJECT_ROOT = directory
    description = Path(directory) / 'src/rl_sar_zoo/0315_description'
    mjcf = description / 'mjcf'
    mjcf.mkdir(parents=True)
    (description / 'meshes').mkdir()
    original = ROOT / 'src/rl_sar_zoo/0315_description'
    for mesh in (original / 'meshes').glob('*.STL'):
        (description / 'meshes' / mesh.name).symlink_to(mesh)
    for name in ['0315.xml', 'scene.xml']:
        shutil.copyfile(original / 'mjcf' / name, mjcf / name)
    shutil.copyfile(original / 'unitree_hfield.png', mjcf / 'source.png')
    failures = []
    for preset in terrain.TERRAIN_PRESETS:
        generator = terrain.TerrainGenerator('0315')
        generator.generate(preset, seed=42)
        path = generator.save('scene_' + preset)
        result = subprocess.run([str(ROOT / 'cmake_build/bin/rl_sim_mujoco'), '--validate-scene', path], capture_output=True, text=True)
        if result.returncode:
            failures.append(f'{preset}: {result.stderr.strip()}')
        if preset in ('perlin_hfield', 'image_hfield', 'mixed', 'extreme'):
            assert generator.root.findall('asset/hfield'), f'{preset} silently omitted its heightfield'
    assert not failures, '\n'.join(failures)
print('All ten generated terrain presets compile as 0315 scenes')
