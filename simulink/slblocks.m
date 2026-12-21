function blkStruct = slblocks
%SLBLOCKS Show the VFOPID library in the Simulink Library Browser.
    Browser.Library = 'vfopid_lib';
    Browser.Name    = 'VFOPID Toolbox';
    blkStruct.Browser = Browser;
end
