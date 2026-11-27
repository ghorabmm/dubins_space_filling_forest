using Test
include(joinpath(@__DIR__, "..", "tools", "prepare_mission.jl"))

@testset "Constrained mesh preserves concave free space and obstacle islands" begin
    fence = polygon([[0,0],[12,0],[12,12],[8,12],[8,4],[0,4]], "L-shaped fence")
    box = polygon([[-2,-2],[14,-2],[14,14],[-2,14]], "sampling box")
    obstacle = polygon([[9,7],[10,7],[10,8],[9,8]], "interior obstacle")
    forbidden = LibGEOS.union(difference(box,fence),obstacle)
    triangles, delta = triangulate_forbidden(forbidden)
    @test length(triangles) > 3
    @test delta < 1e-10
    @test sum(area(t) for t in triangles) ≈ 177.0
    triangle_union = unaryUnion(constrainedDelaunayTriangulation(forbidden))
    @test covers(triangle_union,pointg([5,6]))       # concave notch is forbidden
    @test covers(triangle_union,pointg([9.5,7.5]))   # obstacle inside the fence
    @test !covers(triangle_union,pointg([10,10]))    # free arm of the L
    @test !covers(triangle_union,pointg([2,2]))      # free base of the L
end

@testset "Geometry input validation and decimal pose serialization" begin
    @test_throws ErrorException polygon([[0,0],[1,1],[0,1],[1,0]],"self-intersecting")
    @test_throws ErrorException points2([[NaN,0]],"nonfinite")
    @test_throws ErrorException open_ring([[0,0],[1,0]],"two points")
    for value in (-50.12345678901234,0.0,1e-6,2.0,100000.0)
        text = decimal(value)
        @test !occursin(r"[eE]",text)
        @test parse(Float64,text) ≈ value atol=1e-16
    end
    @test pointsets_equal([[1.0,2.0],[3.0,4.0]],[[3.0,4.0],[1.0,2.0]])
    @test !pointsets_equal([[1.0,2.0]],[[1.0,2.1]])
end

@testset "Mission cache verification rejects changed source inputs" begin
    source = joinpath(@__DIR__,"..","..","motion_planning","dtsp_obstacle_vg",
                      "mission_data","sim","geofence_v3")
    if isdir(source)
        mktempdir() do temporary
            mission = joinpath(temporary,"mission_data","sim","test_mission")
            mkpath(joinpath(mission,"gcc"))
            for filename in ("input_points.yaml","keepout_zones.yaml","scenario_meta.yaml")
                cp(joinpath(source,filename),joinpath(mission,filename))
            end
            for filename in ("inputs.yaml","preprocessing.yaml","meta.yaml")
                cp(joinpath(source,"gcc",filename),joinpath(mission,"gcc",filename))
            end
            changed = YAML.load_file(joinpath(mission,"input_points.yaml"))
            changed["waypoints"]["waypoint0"]["pose"][1] += 1.0
            YAML.write_file(joinpath(mission,"input_points.yaml"),changed)
            output = joinpath(temporary,"output")
            exception = try
                prepare_mission(mission,output)
                nothing
            catch caught
                caught
            end
            @test exception isa ErrorException
            @test occursin("do not match",sprint(showerror,exception))
            @test !isdir(output)
        end
    else
        @test_skip "geofence_v3 cache is not present in this checkout"
    end
end
