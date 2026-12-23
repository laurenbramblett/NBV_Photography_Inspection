% Evaluates the runs in a folder against Fig. 10 of the paper.
% Criterion (fixed before the first run): see the P1..P4 lines at the end.
1;

function [gs, gd, seen] = photo_quality (pose, aim, r)
% Scale and perspective factors (the authors' utility functions) of one photo as it
% was taken: camera towards aim, whole target, true obstacles. seen: target points in
% range and in the field of view whose line of sight stays 0.5 m away from obstacles.
  [hits, xy, ang] = rayTraceGP (pose, r.angles, r.obs, r.target, aim, 1, r.maxRange);
  hits = logical (hits(:));
  gs = 0; gd = 0;
  if (sum (hits) >= 2)
    gs = gammaOccupy (min (1, (max (ang(hits)) - min (ang(hits))) / (pi / 2)));
    xy = xy(hits, :);
    [~, lo] = min (xy(:,2)); [~, hi] = max (xy(:,2));
    gd = gammaPerspective (min (1, abs (norm (xy(lo,:) - pose) - norm (xy(hi,:) - pose)) / norm (xy(hi,:) - xy(lo,:))));
  endif
  seen = false (rows (r.target), 1);
  heading = atan2 (aim(2) - pose(2), aim(1) - pose(1));
  for i = 1:rows (r.target)
    ray = r.target(i,:) - pose; len = norm (ray); ray = ray / len;
    off = mod (atan2 (ray(2), ray(1)) - heading + pi, 2 * pi) - pi;
    along = (r.obs - pose) * ray';
    across = abs ((r.obs - pose) * [-ray(2); ray(1)]);
    seen(i) = len <= r.maxRange && abs (off) <= pi / 4 && ! any (along > 0 & along < len - 0.5 & across < 0.5);
  endfor
endfunction

function [best, value, at_photo, seconds] = heat_map (r, k)
% The authors' score on every 1 m cell near the target, with the data of the planner
% just before the photo of step k.
  before = r.data{k-1};
  [x, y] = meshgrid (1:100, 1:100);
  cells = [x(:), y(:)];
  near = min (pdist2 (cells, r.target), [], 2) <= r.maxRange;
  cells = cells(near, :);
  score = @(p) scoreParticleGP (p, r.angles, r.data{k}.knownObs, r.target, before.gCenter{1}, before.GP{1}, r.options, r.maxRange);
  values = zeros (rows (cells), 1);
  t = tic;
  for i = 1:rows (cells)
    values(i) = score (cells(i,:));
  endfor
  seconds = toc (t) / rows (cells);
  [value, i] = max (values);
  best = cells(i,:);
  at_photo = score (r.data{k}.vehicle(1:2)');
endfunction

warning ('off', 'all');
here = fileparts (fileparts (fileparts (mfilename ('fullpath'))));
addpath (fullfile (here, 'docker', 'octave', 'stubs'));
addpath (fullfile (here, 'utils'));
out = argv (){end};
table = fopen (fullfile (out, 'photos.csv'), 'w');
fprintf (table, 'method,seed,photo,step,x,y,coverage_percent,gamma_s,gamma_d,score,best_score,distance_to_best_m\n');
runs = struct ('proposed', [], 'frontier', []);
first = []; first_distance = []; distances = []; ratios = []; candidate = [];
quality = struct ('proposed', [], 'frontier', []);

for method = {'proposed', 'frontier'}
  m = method{1};
  for file = glob (fullfile (out, [m '_seed*.mat']))'
    r = load (file{1});
    seed = sscanf (file{1}(rindex (file{1}, '_seed'):end), '_seed%d');
    track = cell2mat (cellfun (@(d) d.vehicle(1:2), r.data, 'UniformOutput', false))';
    metres = sum (sqrt (sum (diff (track) .^ 2, 2)));
    left = r.target; photo = 0; seen = false (rows (r.target), 1); coverage = 0;
    for k = 2:numel (r.data)
      pose = r.data{k}.vehicle(1:2)';
      score = NaN; value = NaN; distance = NaN;
      if (strcmp (m, 'proposed'))
        if (! r.data{k}.takePhoto)
          continue;
        endif
        coverage = 100 * mean (r.data{k}.GP{1}.mu > 0.15);
        [best, value, score, seconds] = heat_map (r, k);
        distance = norm (best - pose);
        distances(end+1) = distance; ratios(end+1) = score / value; candidate(end+1) = seconds;
        if (photo == 0)
          first(end+1) = coverage; first_distance(end+1) = distance;
        endif
      else
        % replay of the baseline's bookkeeping, one photo for each step with new points
        if (isempty (left))
          break;
        endif
        [~, ~, ~, points] = rayTraceGP_frontier (pose, r.angles, r.data{k}.knownObs, left, mean (left, 1), 1, r.maxRange);
        if (isempty (points))
          continue;
        endif
        left = left(! ismember (left, points, 'rows'), :);
        coverage = 100 * (1 - rows (left) / rows (r.target));
      endif
      photo++;
      [gs, gd, s] = photo_quality (pose, r.data{k-1}.gCenter{1}, r);
      seen = seen | s;
      quality.(m)(end+1) = gs * gd;
      fprintf (table, '%s,%d,%d,%d,%.2f,%.2f,%.1f,%.3f,%.3f,%.4f,%.4f,%.3f\n', m, seed, photo, k, pose, coverage, gs, gd, score, value, distance);
    endfor
    % the frontier script stores its last photo twice
    n = rows (r.pictureTakenCoords);
    if (n > 1 && isequal (r.pictureTakenCoords(end,:), r.pictureTakenCoords(end-1,:)))
      n--;
    endif
    if (photo != n)
      fprintf ('[eval] WARNING: %s seed %d: %d photos replayed, %d stored\n', m, seed, photo, n);
    endif
    n = rows (r.pictureTakenCoords);
    runs.(m)(end+1,:) = [seed, r.ended, n];
    fprintf ('[eval] %s seed %d: ended %d, photos %d (%d different), coverage %.0f%%, target in line of sight %.0f%%, steps %d, path %.1f m, %.0f s\n', ...
             m, seed, r.ended, n, photo, coverage, 100 * mean (seen), r.step, metres, r.seconds);
  endfor
endfor
fclose (table);

if (isempty (runs.proposed) || isempty (runs.frontier))
  disp ('[demo] only one method was run: no comparison');
  exit (0);
endif
p = runs.proposed; f = runs.frontier;
pd = p(p(:,2) == 1, :); fd = f(f(:,2) == 1, :);
[~, ip, jf] = intersect (pd(:,1), fd(:,1));
need = 0.8;
P1 = mean (p(:,2)) >= need && median (pd(:,3)) == 2;
P2 = mean (f(:,2)) >= need && median (fd(:,3)) >= 21 && median (fd(:,3)) <= 26;
P3 = ! isempty (ip) && all (pd(ip,3) < fd(jf,3));
P4 = abs (median (first) - 73) <= 15;
fprintf ('[demo] photo to best 1 m cell: %.2f +- %.2f m, median %.2f (paper 0.85 +- 0.68, other scenario); score / best score median %.3f, minimum %.3f\n', ...
         mean (distances), std (distances), median (distances), median (ratios), min (ratios));
fprintf ('[demo] the same for the first photo of each run: %.2f +- %.2f m\n', mean (first_distance), std (first_distance));
fprintf ('[demo] quality gamma_s*gamma_d: proposed median %.3f (min %.3f), frontier median %.3f (max %.3f)\n', ...
         median (quality.proposed), min (quality.proposed), median (quality.frontier), max (quality.frontier));
fprintf ('[demo] time per candidate view: %.2f ms (paper, arXiv v1: 1.79 ms)\n', 1000 * mean (candidate));
fprintf ('[demo] P1 proposed ended %d/%d, median photos %g (paper 2): %d\n', sum (p(:,2)), rows (p), median (pd(:,3)), P1);
fprintf ('[demo] P2 frontier ended %d/%d, median photos %g (paper 26, accepted 21..26): %d\n', sum (f(:,2)), rows (f), median (fd(:,3)), P2);
fprintf ('[demo] P3 fewer photos than the frontier method in %d/%d seeds: %d\n', sum (pd(ip,3) < fd(jf,3)), numel (ip), P3);
fprintf ('[demo] P4 coverage after the first photo, median %.0f%% (paper about 73%%, accepted 58..88): %d\n', median (first), P4);
verdict = {'FAIL', 'PASS'};
fprintf ('[demo] RESULT: %s\n', verdict{1 + (P1 && P2 && P3 && P4)});
