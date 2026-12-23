function options = optimoptions (varargin)
% Stand-in: Octave's fminunc (BFGS) takes only the iteration limit used by the authors.
  options = optimset ('MaxIter', 1000);
endfunction
