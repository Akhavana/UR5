function saveCalibration(file,data)
% Keep one local backup of the previous measurement.
if isfile(file)
    [ok,msg]=copyfile(file,[file '.bak'],'f');
    assert(ok,'Could not back up calibration: %s',msg);
end
save(file,'-struct','data');
fprintf('Saved: %s\n',file);
end
