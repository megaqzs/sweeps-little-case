import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import io
import numpy as np
import cairosvg

from PIL import Image
from rasterio.features import shapes
from shapely.geometry import shape, GeometryCollection, LineString
from shapely.ops import unary_union, split
from shapely.affinity import rotate, translate
from scipy.optimize import minimize


def svg_to_geometry(svg_string, resolution=800):
    """
    Convert an SVG layer into Shapely geometry.

    Supports filled paths, multiple shapes, holes,
    and SVG transformations handled by CairoSVG.
    """

    png = cairosvg.svg2png(
        bytestring=svg_string.encode(),
        output_width=resolution
    )

    image = Image.open(io.BytesIO(png)).convert("RGBA")

    alpha = np.asarray(image)[:, :, 3]

    mask = (alpha > 127).astype(np.uint8)

    polygons = []

    for geom, value in shapes(mask, mask=mask.astype(bool)):
        if value == 1:
            polygons.append(shape(geom))

    if not polygons:
        raise ValueError("SVG contains no visible geometry")

    return unary_union(polygons)


class RigidSweptOptimizer:

    def __init__(
        self,
        geometry,
        start=(0, 0),
        start_angle=0,
        direction=(1, 0),
        lambda_length=0.1,
        lambda_rotation=0.01,
        waypoints=5,
        target_offset=(0, 0),
        samples_per_segment=12,
        end_margin=0
    ):

        self.end_margin = end_margin
        self.geometry = geometry
        self.start = np.asarray(start, dtype=float)
        self.start_angle = float(start_angle)
        self.angle_scale = self.geometry.minimum_rotated_rectangle.length/10

        self.direction = np.asarray(
            direction, dtype=float
        )
        self.direction /= np.linalg.norm(self.direction)
        self.target_offset = np.asarray(target_offset, dtype=float)

        self.lambda_length = lambda_length
        self.lambda_rotation = lambda_rotation

        self.waypoints = waypoints
        self.samples_per_segment = samples_per_segment

        # Initial leading edge projection.
        initial = self.pose_geometry(
            self.start, self.start_angle
        )
        
        self.initial_trailing_edge, self.initial_leading_edge = (
            self.projected_bounds(initial)
        )


    @staticmethod
    def wrap_angle(angle):
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def pose_geometry(self, position, angle):
        """Apply a rigid transformation to the SVG geometry."""

        rotated = rotate(
            self.geometry,
            angle,
            origin=(0, 0),
            use_radians=True
        )

        return translate(
            rotated,
            xoff=position[0],
            yoff=position[1]
        )

    def projected_bounds(self, geometry, direction=None):
        """
        Return minimum and maximum projections
        along the clearance direction.
        """

        hull = geometry.convex_hull
        coords = np.asarray(hull.exterior.coords)

        projections = coords @ self.direction

        return projections.min(), projections.max()

    def clearance_margin(self, position, angle):
        """
        Positive when the object has cleared its
        original projected span.
        """

        geom = self.pose_geometry(position, angle)

        trailing_edge, _ = self.projected_bounds(geom)

        return trailing_edge - self.initial_leading_edge

    def interpolate_pose(self, a, b, t):

        position = a[:2] + t * (b[:2] - a[:2])

        angle_delta = self.wrap_angle(b[2] - a[2])

        angle = a[2] + t * angle_delta

        return np.array([
            position[0],
            position[1],
            angle
        ])

    def make_path(self, variables):
    
        nodes = variables.reshape(self.waypoints, 3).copy()
    
        # Convert scaled angular variables back to radians.
        nodes[:, 2] /= self.angle_scale
    
        start_pose = np.array([
            self.start[0],
            self.start[1],
            self.start_angle
        ])
    
        return np.vstack([start_pose, nodes])

    def clip_to_uncleared_region(self, geometry):
        """
        Keep only the part of the geometry that has not yet
        cleared the original projected span.
        """
    
        # Original leading-edge projection.
        clip_position = self.initial_leading_edge
    
        # Construct a sufficiently large half-plane.
        minx, miny, maxx, maxy = geometry.bounds
    
        extent = max(
            maxx - minx,
            maxy - miny,
            1
        ) * 500
    
        # A point on the clipping boundary.
        origin = self.direction * clip_position
    
        # Vector perpendicular to the clearance direction.
        perpendicular = np.array([
            -self.direction[1],
            self.direction[0]
        ])
    
        # Construct a large polygon on the uncleared side.
        p1 = origin + perpendicular * extent
        p2 = origin - perpendicular * extent
    
        p3 = p2 - self.direction * extent * 2
        p4 = p1 - self.direction * extent * 2
    
        from shapely.geometry import Polygon
    
        clipping_region = Polygon([
            p1, p2, p3, p4
        ])
    
        return geometry.intersection(clipping_region)

    def evaluate_path(self, path, return_geometry=False):
    
        poses = []
    
        for a, b in zip(path[:-1], path[1:]):
    
            angle_delta = self.wrap_angle(b[2] - a[2])
    
            distance = np.linalg.norm(b[:2] - a[:2])
    
            n = max(
                self.samples_per_segment,
                int(np.ceil(distance / 3)),
                int(np.ceil(abs(angle_delta) / np.radians(1)))
            )
    
            for i in range(n):
    
                t = i / n
    
                pose = np.array([
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    a[2] + t * angle_delta
                ])
    
                poses.append(pose)

    
        poses.append(path[-1].copy())
    
        geometries = []
    
        for p in poses:
    
            geom = self.pose_geometry(p[:2], p[2])
    
            clipped = self.clip_to_uncleared_region(geom)
    
            geometries.append(clipped)
    
        swept = unary_union(geometries)
    
        if return_geometry:
            return poses, swept
    
        return poses, swept.area
    
    def objective(self, variables):
    
        path = self.make_path(variables)
    
        poses, area = self.evaluate_path(path)
    
        positions = path[:, :2]
        angles = path[:, 2]
    
        length = np.linalg.norm(
            np.diff(positions, axis=0), axis=1
        ).sum()
    
        rotation = np.abs(
            np.diff(angles)
        ).sum()
    
        return (
            area
            + self.lambda_length * length
            + self.lambda_rotation * rotation
        )

    def intermediate_clearance_constraints(self, variables):
        # make sure that each position is after the first in the clearance direction, ignoring rotation
        nodes = variables.reshape(self.waypoints, 3)
        margins = [(b-a) @ self.direction for a, b in zip(nodes[:1],nodes[1:])]
        return margins + 1e-2

    def constraint(self, variables):
        endpoint = variables.reshape(
            self.waypoints, 3
        )[-1]

        return self.clearance_margin(
            endpoint[:2], endpoint[2]
        )-self.end_margin

    def export_animation(
        self,
        result,
        filename="optimized_motion.gif",
        fps=30,
        frames_per_pose=1,
        show_swept=True
    ):
        """
        Animate the optimized rigid-body motion.
    
        Green: Original object
        Blue: Moving object
        Orange: Swept region
        Dashed blue: Trajectory
        """
    
        path = result["path"]
        swept = result["swept_geometry"]
    
        # Interpolate poses for smoother animation.
        animation_poses = []
    
        for a, b in zip(path[:-1], path[1:]):
    
            angle_delta = self.wrap_angle(b[2] - a[2])
    
            for i in range(frames_per_pose):
    
                t = i / frames_per_pose
    
                animation_poses.append(
                    np.array([
                        a[0] + t * (b[0] - a[0]),
                        a[1] + t * (b[1] - a[1]),
                        a[2] + t * angle_delta
                    ])
                )
    
        animation_poses.append(path[-1])
    
        # Determine visualization bounds.
        all_geometry = unary_union([
            swept,
            self.pose_geometry(path[0][:2], path[0][2]),
            self.pose_geometry(path[-1][:2], path[-1][2])
        ])
    
        minx, miny, maxx, maxy = all_geometry.bounds
    
        margin = max(
            (maxx - minx) * 0.1,
            (maxy - miny) * 0.1,
            1
        )
    
        fig, ax = plt.subplots(figsize=(9, 7))
    
        ax.set_aspect("equal")
        ax.set_xlim(minx - margin, maxx + margin)
        ax.set_ylim(miny - margin, maxy + margin)
    
        ax.set_title("Optimized Rigid-Body Motion")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
    
        ax.grid(alpha=0.2)
    
        # Draw polygon geometry, including holes.
        def draw_geometry(geometry, color, alpha, edgecolor=None):
    
            if geometry.geom_type == "Polygon":
                polygons = [geometry]
    
            elif geometry.geom_type == "MultiPolygon":
                polygons = list(geometry.geoms)
    
            elif geometry.geom_type == "GeometryCollection":
                polygons = [
                    g for g in geometry.geoms
                    if g.geom_type == "Polygon"
                ]
    
            else:
                polygons = []
    
            patches = []
    
            for polygon in polygons:
    
                exterior = np.asarray(polygon.exterior.coords)
    
                patch = ax.fill(
                    exterior[:, 0],
                    exterior[:, 1],
                    color=color,
                    alpha=alpha,
                    edgecolor=edgecolor,
                    linewidth=0.8
                )[0]
    
                patches.append(patch)
    
                for hole in polygon.interiors:
    
                    coords = np.asarray(hole.coords)
    
                    hole_patch = ax.fill(
                        coords[:, 0],
                        coords[:, 1],
                        color="white",
                        alpha=1
                    )[0]
    
                    patches.append(hole_patch)
    
            return patches
    
        # Static swept region.
        if show_swept:
    
            draw_geometry(
                swept,
                color="#f97316",
                alpha=0.25,
                edgecolor="#ea580c"
            )
    
        # Original object.
        start_geometry = self.pose_geometry(
            path[0][:2],
            path[0][2]
        )
    
        draw_geometry(
            start_geometry,
            color="#16a34a",
            alpha=0.6,
            edgecolor="#15803d"
        )
    
        # Final object.
        final_geometry = self.pose_geometry(
            path[-1][:2],
            path[-1][2]
        )
    
        draw_geometry(
            final_geometry,
            color="#2563eb",
            alpha=0.2,
            edgecolor="#1d4ed8"
        )
    
        # Trajectory line.
        trajectory_line, = ax.plot(
            [],
            [],
            "--",
            color="#2563eb",
            linewidth=1.5,
            label="Trajectory"
        )
    
        # Moving object reference point.
        marker, = ax.plot(
            [],
            [],
            "ro",
            markersize=5
        )
    
        # Current object patches.
        moving_patches = []
    
        # Animation progress text.
        progress_text = ax.text(
            0.02,
            0.97,
            "",
            transform=ax.transAxes,
            verticalalignment="top"
        )
    
        def update(frame):
    
            nonlocal moving_patches
    
            # Remove previous object.
            for patch in moving_patches:
                patch.remove()
    
            moving_patches = []
    
            pose = animation_poses[frame]
    
            # Transform the original geometry.
            current_geometry = self.pose_geometry(
                pose[:2],
                pose[2]
            )
    
            moving_patches = draw_geometry(
                current_geometry,
                color="#2563eb",
                alpha=0.9,
                edgecolor="#1d4ed8"
            )
    
            # Update trajectory.
            current_path = np.asarray(
                animation_poses[:frame + 1]
            )
    
            trajectory_line.set_data(
                current_path[:, 0],
                current_path[:, 1]
            )
    
            marker.set_data(
                [pose[0]],
                [pose[1]]
            )
    
            progress_text.set_text(
                f"Frame: {frame + 1}/{len(animation_poses)}\n"
                f"Position: ({pose[0]:.2f}, {pose[1]:.2f})\n"
                f"Angle: {np.degrees(pose[2]):.1f}°"
            )
    
            return (
                moving_patches
                + [trajectory_line, marker, progress_text]
            )
    
        animation = FuncAnimation(
            fig,
            update,
            frames=len(animation_poses),
            interval=1000 / fps,
            blit=False
        )
    
        animation.save(
            filename,
            writer=PillowWriter(fps=fps)
        )
    
        plt.close(fig)
    
        print("Animation saved:", filename)
    
        return filename
    def export_svg(
        self,
        result,
        filename="optimized_path.svg",
        padding=20,
        show_samples=True
    ):
        """
        Export optimized path and swept geometry to SVG.

        Coordinates are transformed into SVG screen coordinates
        (Y axis points downward).
        """

        from shapely.geometry import mapping
        from shapely.ops import unary_union

        path = result["path"]
        swept = result["swept_geometry"]

        start_geometry = self.pose_geometry(
            self.start, self.start_angle
        )

        final_pose = path[-1]

        final_geometry = self.pose_geometry(
            final_pose[:2], final_pose[2]
        )

        # Collect everything to determine drawing bounds.
        all_geometry = unary_union([
            swept,
            start_geometry,
            final_geometry
        ])

        minx, miny, maxx, maxy = all_geometry.bounds

        width = maxx - minx
        height = maxy - miny

        scale = 1.0

        view_width = width + 2 * padding
        view_height = height + 2 * padding

        def transform_point(x, y):
            return (
                x - minx + padding,
                maxy - y + padding
            )

        def polygon_to_svg(geom, fill, opacity, stroke="none",
                           stroke_width=0.5):

            if geom.geom_type == "Polygon":
                polygons = [geom]

            elif geom.geom_type == "MultiPolygon":
                polygons = list(geom.geoms)

            elif geom.geom_type == "GeometryCollection":
                polygons = [
                    g for g in geom.geoms
                    if g.geom_type == "Polygon"
                ]

            else:
                return ""

            output = []

            for polygon in polygons:

                def ring_to_path(ring):
                    coords = list(ring.coords)

                    points = [
                        transform_point(x, y)
                        for x, y in coords
                    ]

                    return (
                        "M " +
                        " L ".join(
                            f"{x:.4f},{y:.4f}"
                            for x, y in points
                        ) +
                        " Z "
                    )

                d = ring_to_path(polygon.exterior)

                for interior in polygon.interiors:
                    d += ring_to_path(interior)

                output.append(
                    f'<path d="{d}" fill="{fill}" '
                    f'fill-rule="evenodd" opacity="{opacity}" '
                    f'stroke="{stroke}" '
                    f'stroke-width="{stroke_width}"/>'
                )

            return "\n".join(output)

        def pose_path(poses):

            points = [
                transform_point(p[0], p[1])
                for p in poses
            ]

            return " ".join(
                f"{x:.3f},{y:.3f}"
                for x, y in points
            )

        svg_parts = []

        svg_parts.append(
            f'<svg xmlns="http://www.w3.org/2000/svg" '
            f'width="{view_width:.2f}" '
            f'height="{view_height:.2f}" '
            f'viewBox="0 0 {view_width:.2f} {view_height:.2f}">'
        )

        svg_parts.append("""
        <style>
            .trajectory {
                fill: none;
                stroke: #2563eb;
                stroke-width: 1.5;
                stroke-dasharray: 4 2;
                stroke-linecap: round;
                stroke-linejoin: round;
            }
            .label {
                font-family: sans-serif;
                font-size: 4px;
                fill: #222;
            }
        </style>
        """)

        # Background.
        svg_parts.append(
            f'<rect width="{view_width}" height="{view_height}" '
            'fill="#ffffff"/>'
        )

        # Swept region.
        svg_parts.append(
            polygon_to_svg(
                swept,
                fill="#f97316",
                opacity="0.30",
                stroke="#ea580c",
                stroke_width=0.3
            )
        )

        # Original object.
        svg_parts.append(
            polygon_to_svg(
                start_geometry,
                fill="#16a34a",
                opacity="0.8",
                stroke="#15803d"
            )
        )

        # Final object.
        svg_parts.append(
            polygon_to_svg(
                final_geometry,
                fill="#2563eb",
                opacity="0.65",
                stroke="#1d4ed8"
            )
        )

        # Trajectory.
        svg_parts.append(
            f'<polyline points="{pose_path(path)}" '
            'class="trajectory"/>'
        )

        # Reference point markers.
        for pose in [path[0], path[-1]]:

            x, y = transform_point(pose[0], pose[1])

            svg_parts.append(
                f'<circle cx="{x}" cy="{y}" r="1.5" '
                'fill="#111827"/>'
            )

        # Legend.
        legend_y = view_height - 8

        svg_parts.append(
            f'<g transform="translate(5,{legend_y})">'
            '<rect x="0" y="-3" width="4" height="3" '
            'fill="#f97316" opacity="0.5"/>'
            '<text x="6" y="0" class="label">Swept area</text>'
            '<rect x="30" y="-3" width="4" height="3" '
            'fill="#16a34a"/>'
            '<text x="36" y="0" class="label">Start</text>'
            '<rect x="50" y="-3" width="4" height="3" '
            'fill="#2563eb"/>'
            '<text x="56" y="0" class="label">End</text>'
            '</g>'
        )

        svg_parts.append('</svg>')

        with open(filename, "w", encoding="utf-8") as f:
            f.write("\n".join(svg_parts))

        return filename

    def optimize(self, initial=None, max_iterations=20000):

        if initial is None:

            # Straight-line initial guess.
            initial_geometry = self.pose_geometry(
                self.start,
                self.start_angle
            )
            
            bounds = self.projected_bounds(initial_geometry)
            projected_width = bounds[1]-bounds[0]

            target = (
                self.start
                + self.direction * (projected_width+self.end_margin)
                + self.target_offset
            )

            initial = np.zeros((self.waypoints, 3))

            for i in range(self.waypoints):
                t = (i + 1) / self.waypoints

                initial[i, :2] = (
                    self.start + t * (target - self.start)
                )

                initial[i, 2] = self.angle_scale * self.start_angle

        result = minimize(
            self.objective,
            initial.flatten(),
            method="COBYQA",
            constraints=[
                {
                    "type": "ineq",
                    "fun": self.constraint
                },
                {
                    "type": "ineq",
                    "fun": self.constraint
                }
            ],
            options={
                "disp": True,
                "maxiter": max_iterations,
                "initial_tr_radius": 50,
                "feasibility_tol": 1e-4
            }
        )

        path = self.make_path(result.x)

        poses, swept = self.evaluate_path(
            path, return_geometry=True
        )

        return {
            "path": np.asarray(poses),
            "swept_geometry": swept,
            "swept_area": swept.area,
            "success": result.success,
            "objective": result.fun,
            "optimizer_result": result
        }



# Read your SVG layer.
with open("object.svg", "r") as f:
    svg = f.read()

geometry = svg_to_geometry(svg)

optimizer = RigidSweptOptimizer(
    geometry=geometry,

    start=(0, 0),
    start_angle=0,

    # Direction in which the object must clear its span.
    direction=(-1, 0),

    lambda_length=1.0,
    lambda_rotation=1.0,

    waypoints=20,
    samples_per_segment=6,
    target_offset=(0,100),
    end_margin=150
)

result = optimizer.optimize()

print("Success:", result["success"])
print("Swept area:", result["swept_area"])
print("Optimized poses:")
print(result["path"])

# Save the swept region for visualization.
from shapely import wkt

with open("swept_region.wkt", "w") as f:
    f.write(wkt.dumps(result["swept_geometry"]))
optimizer.export_animation(result)
optimizer.export_svg(result)
#result = optimizer.optimize()
#
#optimizer.export_svg(
#    result,
#    filename="optimized_path.svg"
#)
