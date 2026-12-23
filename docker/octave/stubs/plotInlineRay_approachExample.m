% Headless replacement of the drawing script: it runs in the workspace of the
% authors' script, so it only prints the state and checks the step limit
% (the authors' loop has none).
ax2 = []; ax3 = [];
printf ('STEP %d vehicle %.2f %.2f best %.2f %.2f value %.4f next %.2f %.2f left %d photos %d\n', ...
        step, vehicle(1:2), gBest_pos, gBest_val, nextGoal(1:2), rows (pthObj), rows (pictureTakenCoords));
if (step > str2double (getenv ('NBV_MAX_STEPS')))
  error ('nbv:limit', 'step limit reached');
endif
