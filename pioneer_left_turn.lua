-- =============================================================================
-- Lab 4 (Plan B, Additional Variant 1 - Always Turn LEFT on Obstacles)
-- Robot: Pioneer P3DX with modified Braitenberg weights
-- Compatibility: CoppeliaSim 4.11 rev 2
-- Student: Shylenko M. P., group SPm-25-1
-- =============================================================================

sim = require('sim')

local function findObj(name)
    local candidates = {
        './' .. name,
        '../' .. name,
        '../visible/' .. name,
        '/PioneerP3DX/' .. name,
        '/PioneerP3DX/visible/' .. name,
        '/' .. name,
    }
    for _, path in ipairs(candidates) do
        local ok, h = pcall(sim.getObject, path)
        if ok and h then
            return h
        end
    end
    error('Object not found: ' .. name)
end

function sysCall_init()
    motorLeft = findObj('leftMotor')
    motorRight = findObj('rightMotor')

    usensors = {}
    for i = 1, 16 do
        local ok1, h = pcall(findObj, 'ultrasonicSensor[' .. (i - 1) .. ']')
        if ok1 then
            usensors[i] = h
        else
            usensors[i] = findObj('ultrasonicSensor' .. i)
        end
    end

    noDetectionDist = 0.5
    maxDetectionDist = 0.2
    detect = {}
    for i = 1, 16 do
        detect[i] = 0
    end

    -- Modified Braitenberg weights (Variant 1: ALWAYS turn LEFT on any front obstacle)
    -- All 8 front sensors strongly brake/reverse left wheel and accelerate right wheel
    braitenbergL = {-1.2, -1.4, -1.6, -1.8, -1.8, -1.6, -1.4, -1.2,  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
    braitenbergR = { 0.4,  0.5,  0.6,  0.8,  0.8,  0.6,  0.5,  0.4,  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
    v0 = 2.0

    print('[PioneerP3DX] Variant 1 (always turn LEFT) script started!')
end

function sysCall_actuation()
    for i = 1, 16 do
        local res, dist = sim.readProximitySensor(usensors[i])
        if (res > 0) and (dist < noDetectionDist) then
            if dist < maxDetectionDist then
                dist = maxDetectionDist
            end
            detect[i] = 1 - ((dist - maxDetectionDist) / (noDetectionDist - maxDetectionDist))
        else
            detect[i] = 0
        end
    end

    local vLeft = v0
    local vRight = v0
    for i = 1, 16 do
        vLeft = vLeft + braitenbergL[i] * detect[i]
        vRight = vRight + braitenbergR[i] * detect[i]
    end

    sim.setJointTargetVelocity(motorLeft, vLeft)
    sim.setJointTargetVelocity(motorRight, vRight)
end
