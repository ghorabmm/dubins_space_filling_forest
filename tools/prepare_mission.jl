#!/usr/bin/env julia

# Convert saved mission preprocessing into native SFF* input. This file never
# includes a planner entry point: the obstacle-aware DTSP solver is not run.
using LibGEOS
using GeoInterface
using YAML
using SHA
using Printf

finite_number(x) = x isa Real && isfinite(Float64(x))

function points2(rows, label)
    points = Vector{Vector{Float64}}()
    for row in rows
        length(row) >= 2 || error("$label has a coordinate with fewer than two values")
        all(finite_number, row[1:2]) || error("$label has a non-finite coordinate")
        push!(points, Float64[row[1], row[2]])
    end
    return points
end

function open_ring(rows, label)
    points = points2(rows, label)
    length(points) > 1 && first(points) == last(points) && pop!(points)
    length(points) >= 3 || error("$label needs three distinct vertices")
    return points
end

function polygon(rows, label)
    ring = open_ring(rows, label)
    coords = vcat(ring, [first(ring)])
    text = join(["$(p[1]) $(p[2])" for p in coords], ", ")
    geometry = readgeom("POLYGON(($text))")
    isValid(geometry) || error("$label is not a valid polygon")
    area(geometry) > 0 || error("$label has no area")
    return geometry
end

outer_ring(g) = open_ring(GeoInterface.coordinates(g)[1], "polygon exterior")
pointg(p) = LibGEOS.Point(p[1], p[2])

function style_buffer(g, radius, mitre_limit)
    result = bufferWithStyle(g, radius; joinStyle=LibGEOS.GEOSBUF_JOIN_MITRE,
                             mitreLimit=mitre_limit)
    !isEmpty(result) && isValid(result) || error("Buffering produced empty/invalid geometry")
    return result
end

function same_geometry(a, b, label; tolerance=1e-9)
    delta = area(symmetricDifference(a, b))
    delta <= tolerance * max(area(a), area(b), 1.0) ||
        error("$label does not match cached geometry (symmetric-difference area $delta)")
    return delta
end

function pointsets_equal(a, b; tolerance=1e-9)
    length(a) == length(b) || return false
    left = sort([Tuple(p) for p in a])
    right = sort([Tuple(p) for p in b])
    return all(hypot(x[1]-y[1], x[2]-y[2]) <= tolerance for (x,y) in zip(left,right))
end

function exterior_rings(g)
    g isa LibGEOS.Polygon && return [outer_ring(g)]
    rings = Vector{Vector{Vector{Float64}}}()
    for part in getGeometries(g)
        append!(rings, exterior_rings(part))
    end
    return rings
end

function triangulate_forbidden(geometry)
    collection = constrainedDelaunayTriangulation(geometry)
    triangles = collect(getGeometries(collection))
    isempty(triangles) && error("Forbidden geometry produced no triangles")
    for triangle in triangles
        length(outer_ring(triangle)) == 3 || error("GEOS returned a non-triangle")
    end
    triangulated = unaryUnion(collection)
    delta = same_geometry(geometry, triangulated, "Constrained triangulation")
    sum_area = sum(area(t) for t in triangles)
    abs(sum_area-area(geometry)) <= 1e-9 * max(area(geometry),1.0) ||
        error("Triangulation has missing or overlapping area")
    return triangles, delta
end

function decimal(x)
    # SFF*'s pose/range parser accepts ordinary decimal notation, not exponents.
    @sprintf("%.17f", Float64(x))
end
pose_text(p) = "[" * join(decimal.(p), "; ") * "]"

function prepare_mission(mission_dir, output_dir; seed=1, iterations=100000)
    mission_dir = abspath(mission_dir)
    output_dir = abspath(output_dir)
    cache_dir = joinpath(mission_dir, "gcc")
    paths = Dict(
        "input_points" => joinpath(mission_dir,"input_points.yaml"),
        "keepout_zones" => joinpath(mission_dir,"keepout_zones.yaml"),
        "scenario_meta" => joinpath(mission_dir,"scenario_meta.yaml"),
        "cached_inputs" => joinpath(cache_dir,"inputs.yaml"),
        "cached_preprocessing" => joinpath(cache_dir,"preprocessing.yaml"),
        "cached_meta" => joinpath(cache_dir,"meta.yaml"),
    )
    for (label,path) in paths
        isfile(path) || error("Missing $label file: $path")
    end
    raw = YAML.load_file(paths["input_points"])
    constraints = YAML.load_file(paths["keepout_zones"])
    scenario = YAML.load_file(paths["scenario_meta"])
    inputs = YAML.load_file(paths["cached_inputs"])
    prep = YAML.load_file(paths["cached_preprocessing"])
    meta = YAML.load_file(paths["cached_meta"])
    prep["obstacle_mode"] == "buffered" || error("Expected buffered saved preprocessing")
    get(prep,"geofence_enabled",false) || error("Saved mission does not enable its geofence")
    get(prep,"buffer_join_style",nothing) == "mitre" || error("Only recorded mitre buffers are supported")
    seed >= 0 || error("Seed must be nonnegative")
    iterations >= 1 || error("Iterations must be positive")

    keys_sorted = sort(collect(keys(raw["waypoints"])))
    originals = points2([raw["waypoints"][k]["pose"] for k in keys_sorted], "waypoints")
    cached_originals = points2(inputs["original_waypoints"], "cached original waypoints")
    originals == cached_originals || error("Saved inputs do not match the current waypoint file")
    length(originals) == prep["raw_target_count"] || error("Cached raw-target count mismatch")

    obstacle_names = sort(collect(keys(constraints["keepout_zones"])))
    original_obstacles = [open_ring([p["point"] for p in constraints["keepout_zones"][k]["coordinates"]], k)
                          for k in obstacle_names]
    raw_obstacles = [polygon(rows, "obstacle $name") for (rows,name) in zip(original_obstacles,obstacle_names)]
    raw_geofence = open_ring([p["point"] for p in constraints["geofence_polygon"]["coordinates"]], "raw geofence")
    raw_geofence_geometry = polygon(raw_geofence, "raw geofence")
    same_geometry(raw_geofence_geometry, polygon(prep["raw_geofence_vertices"], "cached raw fence"), "Raw geofence")

    radius = Float64(prep["obstacle_buffer_radius"])
    fence_buffer = Float64(prep["geofence_buffer"])
    mitre = Float64(prep["buffer_mitre_limit"])
    all(x -> isfinite(x) && x >= 0, (radius,fence_buffer)) || error("Invalid cached buffer radius")
    mitre > 0 && isfinite(mitre) || error("Invalid mitre limit")
    robot_length = Float64(prep["robot_length"])
    robot_width = Float64(prep["robot_width"])
    footprint = 0.5 * hypot(robot_length,robot_width)
    isapprox(footprint, prep["r_footprint"]; atol=1e-12) || error("Cached robot footprint mismatch")
    buffered = [style_buffer(g,radius,mitre) for g in raw_obstacles]
    safe_fence = polygon(prep["safe_geofence_vertices"], "cached safe geofence")
    same_geometry(safe_fence, style_buffer(raw_geofence_geometry,-fence_buffer,mitre), "Safe geofence")
    same_geometry(safe_fence, polygon(inputs["safe_geofence_vertices"],"cached input safe fence"), "Input-cache safe geofence")

    # Verify filtering and clustering against the cache, but preserve its exact
    # target ordering. Dict iteration order must not reorder mission city IDs.
    exclusion = Float64(prep["obstacle_waypoint_clearance_radius"])
    fence_exclusion = Float64(prep["geofence_waypoint_clearance_buffer"])
    filter_obstacles = [style_buffer(g,exclusion,mitre) for g in raw_obstacles]
    filter_fence = style_buffer(raw_geofence_geometry,-fence_exclusion,mitre)
    valid = [p for p in originals if covers(filter_fence,pointg(p)) &&
             !any(intersects(o,pointg(p)) for o in filter_obstacles)]
    cached_valid = points2(inputs["valid_waypoints"], "cached valid waypoints")
    pointsets_equal(valid,cached_valid) || error("Current obstacle/fence filtering differs from saved preprocessing")
    length(valid) == prep["valid_target_count"] || error("Valid-target count mismatch")
    clustered = points2(inputs["clustered_waypoints"], "clustered waypoints")
    ws_x, ws_y = Float64(meta["ws_x"]), Float64(meta["ws_y"])
    cells = Dict{Tuple{Int,Int},Vector{Vector{Float64}}}()
    for p in valid
        push!(get!(cells,(floor(Int,p[1]/ws_x),floor(Int,p[2]/ws_y)),Vector{Vector{Float64}}()),p)
    end
    expected_clustered = [[sum(p[axis] for p in cell)/length(cell) for axis in 1:2] for cell in values(cells)]
    pointsets_equal(clustered,expected_clustered) || error("Saved clustered targets differ from current mission preprocessing")

    depot = points2([scenario["robot_initial_position"]], "depot")[1]
    cached_depot = Float64.(meta["robot_initial_position"])
    depot == cached_depot || error("Saved depot differs from scenario metadata")
    yaw = Float64(scenario["yaw_init"])
    isfinite(yaw) && isapprox(yaw,Float64(meta["yaw_init"]);atol=1e-12) || error("Saved depot heading differs from mission metadata")
    cities = vcat([[depot[1],depot[2],yaw]], [[p[1],p[2],0.0] for p in clustered])
    for (id,p) in enumerate(cities)
        covers(safe_fence,pointg(p)) || error("City $(id-1) is outside the safe geofence")
        any(intersects(o,pointg(p)) for o in buffered) && error("City $(id-1) intersects a buffered obstacle")
    end
    r_min = Float64(meta["r_min"])
    isapprox(r_min,2.0;atol=1e-12) || error("This initial run expects the saved 2 m turning radius")
    padding = 2r_min
    xmin,xmax = getXMin(raw_geofence_geometry)-padding,getXMax(raw_geofence_geometry)+padding
    ymin,ymax = getYMin(raw_geofence_geometry)-padding,getYMax(raw_geofence_geometry)+padding
    bounding_box = polygon([[xmin,ymin],[xmax,ymin],[xmax,ymax],[xmin,ymax]],"sampling box")
    exterior = difference(bounding_box,safe_fence)
    forbidden = exterior
    for obstacle in buffered
        forbidden = LibGEOS.union(forbidden,intersection(obstacle,bounding_box))
    end
    triangles,delta = triangulate_forbidden(forbidden)

    mkpath(output_dir)
    # Export all coordinates without float32 truncation or scientific notation.
    open(joinpath(output_dir,"map.tri"),"w") do io
        println(io,"#Map 2D")
        for triangle in triangles
            println(io,join([decimal(v) for p in outer_ring(triangle) for v in p]," "))
        end
    end
    proxy_epsilon = 1e-6
    open(joinpath(output_dir,"proxy.obj"),"w") do io
        println(io,"# Numerical center proxy; clearance is already in the map buffers.")
        println(io,"o center_proxy")
        println(io,"v -0.000001 -0.000001 0")
        println(io,"v 0.000001 -0.000001 0")
        println(io,"v 0 0.000001 0")
        println(io,"f 1 2 3")
    end
    planner_root = dirname(dirname(dirname(mission_dir)))
    geometry = Dict{String,Any}(
        "mission_dir"=>mission_dir,"mission_id"=>basename(mission_dir),
        "planner_root"=>planner_root,"preprocessed_dir"=>cache_dir,
        "source_scenario_id"=>get(scenario,"scenario_id",nothing),
        "source_paths"=>paths,
        "source_sha256"=>Dict(label=>bytes2hex(sha256(read(path))) for (label,path) in paths),
        "cities"=>cities,"raw_target_count"=>length(originals),
        "valid_target_count"=>length(valid),"removed_target_count"=>length(originals)-length(valid),
        "clustered_target_count"=>length(clustered),"city_count"=>length(cities),
        "original_obstacles"=>original_obstacles,
        "buffered_obstacles"=>[exterior_rings(o) for o in buffered],
        "buffered_obstacles_wkt"=>writegeom.(buffered),
        "raw_geofence"=>raw_geofence,"safe_geofence"=>outer_ring(safe_fence),
        "safe_geofence_wkt"=>writegeom(safe_fence),"forbidden_wkt"=>writegeom(forbidden),
        "bounds"=>Dict("x"=>[xmin,xmax],"y"=>[ymin,ymax]),
        "r_min"=>r_min,"robot_length"=>robot_length,"robot_width"=>robot_width,
        "r_safe"=>Float64(prep["r_safe"]),
        "r_footprint"=>footprint,"obstacle_buffer_radius"=>radius,"geofence_buffer"=>fence_buffer,
        "waypoint_exclusion_radius"=>exclusion,"geofence_waypoint_clearance_buffer"=>fence_exclusion,
        "buffer_join_style"=>"mitre","buffer_mitre_limit"=>mitre,
        "proxy_epsilon"=>proxy_epsilon,"triangle_count"=>length(triangles),
        "triangulation_symmetric_difference_area"=>delta,
        "forbidden_area"=>area(forbidden),"seed"=>seed,"heading_count"=>10,
        "cached_heading_count"=>meta["N"],"baseline_rerun"=>false,
    )
    YAML.write_file(joinpath(output_dir,"geometry.yaml"),geometry)
    config = Dict{String,Any}(
        "problem"=>Dict("solver"=>"sff","optimize"=>true,"iterations"=>iterations,
                        "dimension"=>"2DDubins","seed"=>seed,"fix-start-heading"=>true),
        "robot"=>Dict("path"=>joinpath(output_dir,"proxy.obj"),"type"=>"obj"),
        "TSP-solver"=>Dict("type"=>"LKH","path"=>"solver/lkh/LKH-3.0.6/LKH"),
        "obstacles"=>[Dict("path"=>joinpath(output_dir,"map.tri"),"type"=>"map","position"=>"[0; 0; 0]")],
        "cities"=>pose_text.(cities),
        "range"=>Dict("autodetect"=>false,"x"=>pose_text([xmin,xmax]),"y"=>pose_text([ymin,ymax])),
        "distances"=>Dict("collision"=>0.05,"sampling"=>3.0,"tree"=>6.0),
        "algorithm"=>Dict("m2r-ratio"=>1,"bias"=>0.95,"misses"=>5,"dubins-radius"=>r_min,"dubins-resolution"=>10),
        "save"=>Dict("goals"=>Dict("path"=>joinpath(output_dir,"goals.tri"),"type"=>"map"),
                     "params"=>Dict("path"=>joinpath(output_dir,"params.csv"),"id"=>basename(mission_dir)*"_sff"),
                     "TSP-paths"=>Dict("path"=>joinpath(output_dir,"tour.tri"),"type"=>"map")),
    )
    YAML.write_file(joinpath(output_dir,"mission.yaml"),config)
    println("Prepared $(length(clustered)) mission targets + depot, $(length(triangles)) obstacle triangles")
    println("Mission: ",joinpath(output_dir,"mission.yaml"))
    return geometry
end

function prepare_cli(args=ARGS)
    options = Dict{String,String}()
    i=1
    while i <= length(args)
        key=args[i]
        key in ("--mission-dir","--output-dir","--seed","--iterations") || error("Unknown argument $key")
        i < length(args) || error("Missing value for $key")
        options[key]=args[i+1]
        i+=2
    end
    all(haskey(options,k) for k in ("--mission-dir","--output-dir")) ||
        error("Usage: julia tools/prepare_mission.jl --mission-dir DIR --output-dir DIR [--seed 1] [--iterations 100000]")
    return prepare_mission(options["--mission-dir"],options["--output-dir"];
                           seed=parse(Int,get(options,"--seed","1")),
                           iterations=parse(Int,get(options,"--iterations","100000")))
end

if abspath(PROGRAM_FILE) == @__FILE__
    try
        prepare_cli()
    catch exception
        showerror(stderr,exception)
        println(stderr)
        exit(1)
    end
end
