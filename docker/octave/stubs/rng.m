function rng (seed, varargin)
% Stand-in for MATLAB's rng (seed, 'twister'): gives rand the stream that MATLAB
% and numpy.random.seed give (MT19937, init_genrand). randn is only seeded: its
% values differ from MATLAB's, which uses another normal generator.
  if (seed == 0)
    seed = 5489;                         % MATLAB maps seed 0 to 5489
  endif
  state = zeros (625, 1);
  state(1) = seed;
  for k = 1:623
    x = bitxor (state(k), floor (state(k) / 2^30));
    low = mod (x, 65536);                % 32-bit product without losing bits
    high = floor (x / 65536);
    state(k+1) = mod (mod (1812433253 * high, 65536) * 65536 + 1812433253 * low + k, 2^32);
  endfor
  state(625) = 1;                        % new block at the next draw
  rand ('twister', state);
  randn ('twister', seed);
endfunction
