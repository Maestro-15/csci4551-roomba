import subprocess
from pathlib import Path
from grass_sim.sdf_generator import generate_chunk_sdf

class ModelManager:

    def __init__(self, world_name, output_dir):

        self.world_name = world_name
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # Tracks models successfully spawned by this manager
        self.active_chunks = set()

    # Generate and save an SDF file for a chunk
    def generate_sdf(self, chunk):

        model_name = (
            f"grass_chunk_{chunk['row']}_{chunk['column']}"
        )

        sdf_string = generate_chunk_sdf(chunk, model_name)

        sdf_path = self.output_dir / f"{model_name}.sdf"

        with open(sdf_path, "w") as file:
            file.write(sdf_string)

        return model_name, sdf_path

    # Spawn one chunk into Gazebo
    def spawn_chunk(self, chunk):
        model_name, sdf_path = self.generate_sdf(chunk)

        if model_name in self.active_chunks:
            print(f'{model_name} already exists.')
            return False

        command = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '--world', self.world_name,
            '--file', str(sdf_path),
            '--name', model_name,
        ]

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=10,
            )
        except subprocess.TimeoutExpired as exc:
            print(f'Timed out spawning {model_name}: {command}')
            if exc.stdout:
                print(f'stdout: {exc.stdout}')
            if exc.stderr:
                print(f'stderr: {exc.stderr}')
            return False

        if result.returncode == 0:
            self.active_chunks.add(model_name)
            print(f'Spawned {model_name}')
            return True

        print(f'Failed to spawn {model_name} (rc={result.returncode})')
        if result.stderr:
            print(result.stderr)
        return False

    # Remove one chunk from Gazebo
    def remove_chunk(self, model_name):

        if model_name not in self.active_chunks:
            print(f"{model_name} is not tracked as active.")
            return False

        command = [
            "ros2", "run", "ros_gz_sim", "remove",
            "--ros-args",
            "-p", f"world:={self.world_name}",
            "-p", f"entity_name:={model_name}"
        ]

        result = subprocess.run(
            command,
            capture_output=True,
            text=True
        )

        if result.returncode == 0:
            self.active_chunks.remove(model_name)
            print(f"Removed {model_name}")
            return True

        print(f"Failed to remove {model_name}")
        print(result.stderr)

        return False

    # Spawn every chunk
    def spawn_all(self, chunk_grid):

        spawned = 0

        for chunk in chunk_grid:
            if self.spawn_chunk(chunk):
                spawned += 1

        print(f"Spawned {spawned}/{len(chunk_grid)} chunks.")

    # Remove every tracked chunk
    def remove_all(self):

        for model_name in list(self.active_chunks):
            self.remove_chunk(model_name)