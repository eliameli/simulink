function [east, north, arcID, lastNode] = ...
    road_tracker_step(speed, course, run, roads, start, fixState)
% speed — м/с, course — рад от севера по часовой стрелке.
% Порт fixState оставлен для совместимости со схемой.

persistent arc offset prevSpeed started node waitTicks
persistent reserveArc reserveDistance

if isempty(arc)
    arc = start(1);
    offset = start(2);
    prevSpeed = 0;
    started = false;
    node = 0;
    waitTicks = 0;
    reserveArc = 0;
    reserveDistance = 0;
end

v = max(0,speed);
courseDeg = course*180/pi;

if run == 0
    arc = start(1);
    offset = start(2);
    prevSpeed = v;
    started = false;
    node = 0;
    waitTicks = 0;
    reserveArc = 0;
    reserveDistance = 0;

elseif ~started
    started = true;
    prevSpeed = v;

else
    ds = 0.5*(prevSpeed + v)*0.1;
    prevSpeed = v;
    offset = offset + ds;

    if reserveArc > 0
        reserveDistance = reserveDistance + ds;
        if reserveDistance > roads(reserveArc,5)
            reserveArc = 0;
        end
    end

    while offset >= roads(arc,5)
        fromNode = roads(arc,7);
        nextNode = roads(arc,8);

        [bestArc, secondArc] = chooseExits(roads,arc,fromNode,courseDeg);

        if bestArc == 0
            node = nextNode;
            overrun = offset - roads(arc,5);
            forwardError = abs(mod(courseDeg-roads(arc,6)+180,360)-180);

            if reserveArc > 0 && overrun > 0 && ds > 0 && forwardError < 45
                arc = reserveArc;
                offset = reserveDistance;
                node = roads(arc,7);
                reserveArc = 0;
                reserveDistance = 0;
                waitTicks = 0;
                continue
            end

            offset = roads(arc,5);
            break
        end

        % Прежнее ожидание на развилке: 15 тактов по 0.1 с.
        if secondArc > 0 && waitTicks < 15
            waitTicks = waitTicks + 1;
            break
        end

        waitTicks = 0;
        node = nextNode;
        offset = offset - roads(arc,5);

        if secondArc > 0
            % offset уже включает путь, накопленный за время ожидания.
            reserveArc = secondArc;
            reserveDistance = offset;
            if reserveDistance > roads(reserveArc,5)
                reserveArc = 0;
            end
        end

        arc = bestArc;
    end
end

fraction = min(offset/roads(arc,5),1);
east = roads(arc,1) + fraction*roads(arc,3);
north = roads(arc,2) + fraction*roads(arc,4);
arcID = arc;
lastNode = node;
end


function [bestArc, secondArc] = chooseExits(roads,inArc,fromNode,courseDeg)
% Два лучших выезда к разным соседним узлам.
bestArc = 0;
secondArc = 0;
bestError = inf;
secondError = inf;

for k = roads(inArc,9):roads(inArc,10)
    target = roads(k,8);
    if target == fromNode
        continue
    end

    err = abs(mod(roads(k,6)-courseDeg+180,360)-180);
    if bestArc > 0 && target == roads(bestArc,8)
        if err < bestError
            bestArc = k;
            bestError = err;
        end
    elseif err < bestError
        secondArc = bestArc;
        secondError = bestError;
        bestArc = k;
        bestError = err;
    elseif err < secondError
        secondArc = k;
        secondError = err;
    end
end
end
