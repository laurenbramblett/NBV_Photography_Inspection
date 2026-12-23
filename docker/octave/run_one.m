% Runs one of the authors' scripts, unmodified, with one seed.
% Environment: NBV_SCRIPT, NBV_SEED, NBV_MAX_STEPS, NBV_OUT (MAT file to write).
warning ('off', 'all');
save_default_options ('-binary');
rng (str2double (getenv ('NBV_SEED')));
setenv ('NBV_T0', sprintf ('%.3f', time ()));
try
  source (getenv ('NBV_SCRIPT'));       % starts with "clear all"
catch err
  ended = strcmp (err.identifier, 'nbv:finished');
  if (! ended && ! strcmp (err.identifier, 'nbv:limit'))
    fprintf ('ERROR %s\n', err.message);
    for k = 1:numel (err.stack)
      fprintf ('  at %s:%d\n', err.stack(k).name, err.stack(k).line);
    endfor
    exit (1);
  endif
  seconds = time () - str2double (getenv ('NBV_T0'));
  data = megaData.data; target = goalOriginal{1};
  save ('-binary', getenv ('NBV_OUT'), 'ended', 'seconds', 'step', 'data', 'target', ...
        'pictureTakenCoords', 'M0_GT', 'obs', 'angles', 'maxRange', 'options');
  fprintf ('ended=%d steps=%d photos=%d seconds=%.0f\n', ended, step, rows (pictureTakenCoords), seconds);
  exit (0);
end_try_catch
