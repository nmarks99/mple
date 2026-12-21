function move_step(target)
    return true
end

attempts = 0

function config()
    attempts = attempts + 1
    local config = {
        description_dir = "/description",
        urdf = "robot.urdf",
        base_frame = "base",
        ee_frame = "tool0",
    }

    if TEST_CASE == "bare" or TEST_CASE == "switch" and attempts ~= 2 then
        return config
    end

    config.tool = {
        frame = "tool0",
        shapes = {
            { type = "box", dimensions = {0.1, 0.2, 0.3},
              pose = { position = {0.01, 0.02, 0.03}, orientation = {0.4, 0.5, 0.6} } },
            { type = "cylinder", dimensions = {0.04, 0.12} },
        },
        tcp = { position = {0, 0, 0.15} },
    }

    if TEST_CASE == "switch" then
        config.tool = false
    elseif TEST_CASE == "no_tcp" or TEST_CASE == "fk_no_tcp" or TEST_CASE == "ik_no_tcp" then
        config.tool.tcp = nil
    elseif TEST_CASE == "invalid_tool" then
        config.tool = true
    elseif TEST_CASE == "invalid_frame" then
        config.tool.frame = false
    elseif TEST_CASE == "invalid_shapes" then
        config.tool.shapes = false
    elseif TEST_CASE == "invalid_shape" then
        config.tool.shapes = {false}
    elseif TEST_CASE == "invalid_type" then
        config.tool.shapes[1].type = false
    elseif TEST_CASE == "invalid_dimensions" then
        config.tool.shapes[1].dimensions = {false}
    elseif TEST_CASE == "invalid_pose" then
        config.tool.shapes[1].pose = false
    elseif TEST_CASE == "invalid_position" then
        config.tool.tcp.position = {1, 2}
    elseif TEST_CASE == "invalid_orientation" then
        config.tool.tcp.orientation = {0, false, 0}
    end

    return config
end

if TEST_CASE == "fk_tcp" or TEST_CASE == "fk_no_tcp" then
    function fk(state)
        return nil
    end
elseif TEST_CASE == "ik_tcp" or TEST_CASE == "ik_no_tcp" then
    function ik(pose)
        return nil
    end
end
