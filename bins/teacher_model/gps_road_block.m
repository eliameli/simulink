function gps_road_block(block)
% Level-2 MATLAB S-function. Вход — номер нового GPS-измерения, 0 до старта.
block.NumDialogPrms = 2; % геометрия дорог, таблица измерений
block.DialogPrmsTunable = {'Nontunable', 'Nontunable'};
block.NumInputPorts = 1;
block.InputPort(1).Dimensions = 1;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = 4;
block.OutputPort(1).SamplingMode = 'Sample';
block.SampleTimes = [0.01 0];
block.RegBlockMethod('PostPropagationSetup', @allocate_state);
block.RegBlockMethod('InitializeConditions', @initialize_state);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function allocate_state(block)
block.NumDworks = 1;
block.Dwork(1).Name = 'lastMatch';
block.Dwork(1).Dimensions = 4;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function initialize_state(block)
block.Dwork(1).Data = zeros(4,1);
end

function outputs(block)
index = block.InputPort(1).Data;
state = block.Dwork(1).Data(:).';
if index > 0 && index ~= state(1)
    state = road_match_fix(block.DialogPrm(1).Data, block.DialogPrm(2).Data, index, state);
end
block.OutputPort(1).Data = state(:);
end

function update(block)
block.Dwork(1).Data = block.OutputPort(1).Data;
end
