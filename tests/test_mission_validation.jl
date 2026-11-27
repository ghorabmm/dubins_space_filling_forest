using Test

include(joinpath(@__DIR__, "..", "tools", "validate_mission.jl"))

planner_root = get(ENV, "DTSP_PLANNER_ROOT",
    normpath(joinpath(@__DIR__, "..", "..", "motion_planning", "dtsp_obstacle_vg")))
base_geometry = Dict{String,Any}(
    "planner_root" => planner_root,
    "mission_dir" => joinpath(planner_root, "mission_data", "sim", "geofence_v3"),
    "r_min" => 2.0,
    "buffered_obstacles_wkt" => String[],
    "safe_geofence_wkt" => "POLYGON((-3 -3,3 -3,3 3,-3 3,-3 -3))",
)
load_continuous_helpers(base_geometry)

function circle_fixture()
    poses = [[2cos(2pi * i / 400), 2sin(2pi * i / 400), 2pi * i / 400 + pi / 2] for i in 0:400]
    rows = [vcat(poses[i], poses[i+1]) for i in 1:400]
    geometry = deepcopy(base_geometry)
    geometry["cities"] = poses[[1,101,201]]
    mission = Dict("distances" => Dict("collision" => 0.05))
    params = Dict("status" => "solved", "tour_length" => 4pi)
    return rows, geometry, mission, params
end

@testset "Exported mission route validation" begin
    rows, geometry, mission, params = circle_fixture()
    result = validate_rows(rows, geometry, mission, params)
    @test result["valid"]
    @test result["validated_local_segments"] == 400
    @test result["visited_targets"] == 3
    @test isapprox(result["local_dubins_length_m"], 4pi; atol=1e-9)

    # A native sample crossing a primitive boundary must not acquire an
    # artificial full turn through old Dubins.jl angle wraparound.
    a = [5.2003288578977998, 7.0640347872268681, -1.0662338974199721]
    b = [5.3802600849605229, 6.998520976143852, -0.13859777039331014]
    primitives, local_length = sampled_local_primitives(a, b, 0.1)
    @test local_length <= 0.200001
    @test !isempty(primitives)

    # Reversing a heading without reversing travel must never look valid.
    backwards = deepcopy(rows)
    for row in backwards
        row[3] += pi
        row[6] += pi
    end
    result = validate_rows(backwards, geometry, mission, params)
    @test !result["valid"]
    @test !result["checks"]["forward_direction"]

    disconnected = deepcopy(rows)
    disconnected[100][1] += 0.01
    result = validate_rows(disconnected, geometry, mission, params)
    @test !result["valid"]
    @test !result["checks"]["continuous_xy"]

    long_gap = deepcopy(rows)
    long_gap[100][4] += 0.2
    result = validate_rows(long_gap, geometry, mission, params)
    @test !result["valid"]
    @test !result["checks"]["local_sampling_spacing"]

    # The true circle arc bulges outside its chord. Place a tiny obstacle on
    # the arc, away from both sampled endpoints and the straight chord.
    midpoint = pi / 400
    cx, cy = 2cos(midpoint), 2sin(midpoint)
    delta = 5e-6
    obstacle = "POLYGON(($(cx-delta) $(cy-delta),$(cx+delta) $(cy-delta),$(cx+delta) $(cy+delta),$(cx-delta) $(cy+delta),$(cx-delta) $(cy-delta)))"
    blocked = deepcopy(geometry)
    blocked["buffered_obstacles_wkt"] = [obstacle]
    result = validate_rows(rows, blocked, mission, params)
    @test isempty(result["polyline_obstacle_rows"])
    @test !isempty(result["continuous_obstacle_rows"])
    @test !result["valid"]

    # A concave geofence notch can be crossed between samples even when
    # both ends lie inside the fence.
    concave = deepcopy(geometry)
    concave["safe_geofence_wkt"] = "POLYGON((-3 -3,3 -3,3 0.01,1.99 0.01,1.99 0.02,3 0.02,3 3,-3 3,-3 -3))"
    result = validate_rows(rows, concave, mission, params)
    @test !result["checks"]["inside_safe_geofence"]
    @test !isempty(result["continuous_geofence_rows"])

    extra_target = deepcopy(geometry)
    push!(extra_target["cities"], [0.0, 0.0, 0.0])
    result = validate_rows(rows, extra_target, mission, params)
    @test !result["checks"]["all_targets_visited"]
    @test result["unvisited_city_ids"] == [3]
end
