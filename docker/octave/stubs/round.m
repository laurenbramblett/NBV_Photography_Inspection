function y = round (x, digits)
% MATLAB's round takes a number of digits (utils/mapHybridAStarGrid.m uses 0), Octave's does not.
  if (nargin == 2 && digits != 0)
    y = builtin ('round', x * 10 ^ digits) / 10 ^ digits;
  else
    y = builtin ('round', x);
  endif
endfunction
