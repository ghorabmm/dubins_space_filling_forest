#!/usr/bin/env julia
# Validate the exported SFF geometry. This never invokes either planner.
ENV["GKSwstype"] = get(ENV, "GKSwstype", "100")
using YAML
using LibGEOS

angle_error(a, b) = abs(mod(a - b + pi, 2pi) - pi)
xy_distance(a, b) = hypot(a[1] - b[1], a[2] - b[2])

function read_tour_rows(path)
    rows = Vector{Vector{Float64}}()
    for line in eachline(path)
        stripped = strip(line)
        (isempty(stripped) || startswith(stripped, "#")) && continue
        values = parse.(Float64, split(stripped))
        length(values) == 6 || error("Tour row needs two x/y/yaw poses, got $(length(values)) values")
        all(isfinite, values) || error("Tour contains nonfinite coordinates")
        push!(rows, values)
    end
    isempty(rows) && error("Tour has no segments")
    return rows
end

function read_last_params(path)
    lines = filter(line -> !isempty(strip(line)), readlines(path))
    isempty(lines) && error("Parameters CSV has no rows")
    fields = split(strip(last(lines)), ',')
    length(fields) >= 8 || error("Unexpected SFF parameters CSV layout")
    return Dict("status" => fields[4], "tour_length" => parse(Float64, fields[7]),
                "iterations" => parse(Int, fields[3]), "iteration_id" => parse(Int, fields[2]))
end

function exported_goals_match(path, cities; tolerance=1e-4)
    goals = Vector{Vector{Float64}}()
    for line in eachline(path)
        stripped = strip(line)
        (isempty(stripped) || startswith(stripped, "#")) && continue
        pose = parse.(Float64, split(stripped))
        length(pose) == 3 && all(isfinite, pose) || return false
        push!(goals, pose)
    end
    length(goals) == length(cities) || return false
    return all(xy_distance(goal, city) <= tolerance &&
               angle_error(goal[3], city[3]) <= tolerance for (goal, city) in zip(goals, cities))
end

function load_continuous_helpers(geometry)
    planner_root = get(geometry, "planner_root", dirname(dirname(dirname(geometry["mission_dir"]))))
    source = joinpath(planner_root, "dubins_polygons_collision_detection.jl")
    isfile(source) || error("Continuous validation helper is missing: $source")
    # The helper only defines geometry and Dubins routines. Do not include main.
    if !isdefined(@__MODULE__, :construct_dubins_path)
        include(source)
    end
    return source
end

function sampled_local_primitives(start, finish, radius)
    a = Tuple(Float64.(start))
    b = Tuple(Float64.(finish))
    delta = mod(b[3] - a[3] + pi, 2pi) - pi
    dx, dy = b[1] - a[1], b[2] - a[2]
    chord = hypot(dx, dy)
    # Short samples of pure arcs are an ill-conditioned Dubins boundary case:
    # roundoff can make Dubins.jl return a spurious full loop. Identify exact
    # native straight/constant-radius samples before using the general solver.
    if abs(delta) < 1e-9 && abs(dx * sin(a[3]) - dy * cos(a[3])) < 1e-8 &&
            dx * cos(a[3]) + dy * sin(a[3]) >= 0
        primitive = DubinsPrimitive(:S, a, b, nothing, radius, 0.0,
            bounds_from_points([(a[1], a[2]), (b[1], b[2])]))
        return [primitive], chord
    end
    if abs(delta) > 1e-12
        direction = sign(delta)
        expected_x = a[1] + direction * radius * (sin(b[3]) - sin(a[3]))
        expected_y = a[2] - direction * radius * (cos(b[3]) - cos(a[3]))
        if hypot(b[1] - expected_x, b[2] - expected_y) < 1e-8
            kind = direction > 0 ? :L : :R
            center = (a[1] - direction * radius * sin(a[3]),
                      a[2] + direction * radius * cos(a[3]))
            sweep = abs(delta)
            primitive = DubinsPrimitive(kind, a, b, center, radius, sweep,
                arc_primitive_bounds(kind, a, b, center, radius, sweep))
            return [primitive], radius * sweep
        end
    end
    # Older Dubins.jl also wraps a numerically zero turn to almost 2pi in
    # mixed primitives. Evaluate all six words, remove only that roundoff
    # artifact, and verify the unchanged endpoint before choosing a word.
    best_path = nothing
    best_length = Inf
    for word in (Dubins.LSL, Dubins.LSR, Dubins.RSL, Dubins.RSR, Dubins.RLR, Dubins.LRL)
        code, candidate = Dubins.dubins_path(collect(a), collect(b), radius, word)
        code == 0 || continue
        kinds = primitive_kinds(word)
        for i in eachindex(candidate.params)
            if kinds[i] != :S && abs(candidate.params[i] - 2pi) < 1e-10
                candidate.params[i] = 0.0
            end
        end
        candidate_length = dubins_path_length(candidate)
        candidate_length < best_length || continue
        code, endpoint = dubins_path_sample(candidate, candidate_length)
        code == 0 || continue
        xy_distance(endpoint, b) <= 1e-8 && angle_error(endpoint[3], b[3]) <= 1e-8 || continue
        best_path = candidate
        best_length = candidate_length
    end
    best_path === nothing && error("No numerically consistent local Dubins primitive chain")
    return decompose_dubins_path(best_path), best_length
end

function validate_rows(rows, geometry, mission, params)
    position_tolerance = 1e-4 # accommodates legacy six-significant-digit exports
    heading_tolerance = 1e-4
    radius = Float64(geometry["r_min"])
    step = Float64(mission["distances"]["collision"])
    isfinite(radius) && radius > 0 || error("Invalid radius")
    isfinite(step) && step > 0 || error("Invalid collision sampling step")
    cities = geometry["cities"]
    isempty(cities) && error("Mission contains no required targets")
    first_pose = rows[1][1:3]
    last_pose = rows[end][4:6]
    max_gap = 0.0
    max_heading_gap = 0.0
    for i in 1:length(rows)-1
        max_gap = max(max_gap, xy_distance(rows[i][4:6], rows[i+1][1:3]))
        max_heading_gap = max(max_heading_gap, angle_error(rows[i][6], rows[i+1][3]))
    end
    target_distances = [minimum(min(xy_distance(city, row[1:3]),
                                   xy_distance(city, row[4:6])) for row in rows) for city in cities]
    unvisited = findall(distance -> distance > position_tolerance, target_distances)
    checks = Dict{String,Any}(
        "native_solved" => params["status"] == "solved",
        "finite_positive_reported_length" => isfinite(params["tour_length"]) && params["tour_length"] > 0,
        "all_targets_visited" => isempty(unvisited),
        "continuous_xy" => max_gap <= position_tolerance,
        "continuous_heading" => max_heading_gap <= heading_tolerance,
        "closed_xy" => xy_distance(first_pose, last_pose) <= position_tolerance,
        "closed_heading" => angle_error(first_pose[3], last_pose[3]) <= heading_tolerance,
        "depot_position" => xy_distance(first_pose, cities[1]) <= position_tolerance,
        "depot_heading" => angle_error(first_pose[3], cities[1][3]) <= heading_tolerance,
    )
    obstacles = [LibGEOS.readgeom(wkt) for wkt in geometry["buffered_obstacles_wkt"]]
    fence = LibGEOS.readgeom(geometry["safe_geofence_wkt"])
    polyline_obstacle_rows = Int[]
    polyline_fence_rows = Int[]
    direction_rows = Int[]
    long_rows = Int[]
    continuous_obstacle_rows = Int[]
    continuous_fence_rows = Int[]
    unvalidated_rows = Int[]
    local_errors = String[]
    validated_count = 0
    reconstructed_length = 0.0
    polyline_length = 0.0
    obstacle_cache = build_polygon_geometry_cache(obstacles)
    fence_cache = build_polygon_geometry_cache([fence])
    try
        for (index, row) in enumerate(rows)
            start = row[1:3]
            finish = row[4:6]
            chord = xy_distance(start, finish)
            polyline_length += chord
            segment_geom = chord <= 1e-12 ? LibGEOS.Point(start[1], start[2]) :
                LibGEOS.LineString([Float64[start[1], start[2]], Float64[finish[1], finish[2]]])
            any(obstacle -> LibGEOS.intersects(obstacle, segment_geom), obstacles) &&
                push!(polyline_obstacle_rows, index)
            !LibGEOS.covers(fence, segment_geom) && push!(polyline_fence_rows, index)
            if chord <= 1e-12
                if angle_error(start[3], finish[3]) > heading_tolerance
                    push!(unvalidated_rows, index)
                end
                continue
            end
            if chord > step * 1.01 + position_tolerance
                push!(long_rows, index)
                push!(unvalidated_rows, index)
                continue
            end
            heading_change = mod(finish[3] - start[3] + pi, 2pi) - pi
            chord_heading = atan(finish[2] - start[2], finish[1] - start[1])
            expected_heading = start[3] + heading_change / 2
            if angle_error(chord_heading, expected_heading) > abs(heading_change) / 2 + 0.02
                push!(direction_rows, index)
                push!(unvalidated_rows, index)
                continue
            end
            try
                primitives, local_length = sampled_local_primitives(start, finish, radius)
                # Never replace a gap or bad yaw with a long new Dubins loop.
                if !isfinite(local_length) || local_length > step * 1.05 + position_tolerance
                    push!(unvalidated_rows, index)
                    length(local_errors) < 8 && push!(local_errors,
                        "row $index: shortest pose connector length $local_length exceeds local sampling limit")
                    continue
                end
                validated_count += 1
                reconstructed_length += local_length
                any(entry -> any(primitive -> dubins_primitive_intersects_polygon(primitive, entry), primitives), obstacle_cache.entries) &&
                    push!(continuous_obstacle_rows, index)
                any(primitive -> first_primitive_geofence_violation(primitive, fence_cache.entries[1]) !== nothing, primitives) &&
                    push!(continuous_fence_rows, index)
            catch exception
                push!(unvalidated_rows, index)
                length(local_errors) < 8 && push!(local_errors, "row $index: " * sprint(showerror, exception))
            end
        end
    finally
        destroy_polygon_geometry_cache!(obstacle_cache)
        destroy_polygon_geometry_cache!(fence_cache)
    end
    checks["forward_direction"] = isempty(direction_rows)
    checks["local_sampling_spacing"] = isempty(long_rows)
    checks["all_local_dubins_segments_validated"] = isempty(unvalidated_rows)
    checks["no_obstacle_violations"] = isempty(polyline_obstacle_rows) && isempty(continuous_obstacle_rows)
    checks["inside_safe_geofence"] = isempty(polyline_fence_rows) && isempty(continuous_fence_rows)
    return Dict{String,Any}(
        "valid" => all(values(checks)), "checks" => checks,
        "method" => "exported polyline plus continuous short straight/arc or Dubins checks between adjacent sampled poses; no city-to-city replanning",
        "required_targets" => length(cities), "visited_targets" => length(cities) - length(unvisited),
        "unvisited_city_ids" => unvisited .- 1, "segment_count" => length(rows),
        "validated_local_segments" => validated_count,
        "polyline_length_m" => polyline_length,
        "local_dubins_length_m" => isempty(unvalidated_rows) ? reconstructed_length : nothing,
        "reported_tour_length_m" => params["tour_length"],
        "position_tolerance_m" => position_tolerance, "heading_tolerance_rad" => heading_tolerance,
        "closure_gap_m" => xy_distance(first_pose, last_pose),
        "closure_heading_error_rad" => angle_error(first_pose[3], last_pose[3]),
        "max_interrow_gap_m" => max_gap, "max_interrow_heading_gap_rad" => max_heading_gap,
        "max_target_distance_m" => maximum(target_distances),
        "polyline_obstacle_rows" => polyline_obstacle_rows,
        "polyline_geofence_rows" => polyline_fence_rows,
        "continuous_obstacle_rows" => continuous_obstacle_rows,
        "continuous_geofence_rows" => continuous_fence_rows,
        "backward_or_inconsistent_heading_rows" => direction_rows,
        "long_segment_rows" => long_rows, "unvalidated_local_rows" => unvalidated_rows,
        "local_validation_errors" => local_errors,
    )
end

function main(args=ARGS)
    length(args) == 2 && args[1] == "--run-dir" || error("Usage: julia tools/validate_mission.jl --run-dir ABSOLUTE_RUN_DIR")
    run_dir = abspath(args[2])
    result = try
        geometry = YAML.load_file(joinpath(run_dir, "geometry.yaml"))
        mission = YAML.load_file(joinpath(run_dir, "mission.yaml"))
        helper = load_continuous_helpers(geometry)
        rows = read_tour_rows(joinpath(run_dir, "tour.tri"))
        params = read_last_params(joinpath(run_dir, "params.csv"))
        # Helper functions were just included; invoke the validation in the new world.
        output = Base.invokelatest(validate_rows, rows, geometry, mission, params)
        output["checks"]["exported_goals_match_input"] = exported_goals_match(
            joinpath(run_dir, "goals.tri"), geometry["cities"])
        output["valid"] = all(values(output["checks"]))
        output["continuous_helper"] = helper
        output
    catch exception
        Dict{String,Any}("valid" => false, "error" => sprint(showerror, exception))
    end
    YAML.write_file(joinpath(run_dir, "validation.yaml"), result)
    println("Validation: ", result["valid"] ? "valid" : "INVALID", " (", joinpath(run_dir, "validation.yaml"), ")")
    return result["valid"] ? 0 : 1
end

if abspath(PROGRAM_FILE) == @__FILE__
    exit(main())
end
