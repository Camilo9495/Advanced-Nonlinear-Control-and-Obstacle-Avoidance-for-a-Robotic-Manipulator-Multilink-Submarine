function HFE = compute_HFE(tau, fs, f_c)
%% COMPUTE_HFE - High-Frequency Energy above f_c (unified, nota 38).
    tau = tau(:);
    N = length(tau);
    nfft = 2^nextpow2(N);

    Y  = fft(tau - mean(tau), nfft);
    P2 = abs(Y/nfft).^2;
    P1 = P2(1:nfft/2+1);
    P1(2:end-1) = 2*P1(2:end-1);
    f = fs * (0:(nfft/2)) / nfft;

    df  = f(2) - f(1);
    idx = f >= f_c;
    HFE = sum(P1(idx)) * df;
end
