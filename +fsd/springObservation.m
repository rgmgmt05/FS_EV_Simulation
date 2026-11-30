function s = springObservation(measure,nominal,k)
q=reshape(measure,3,4).';
% N, camber rad, steer rad, compression m, compression velocity m/s.
s=[q(:,1),k(:,6),k(:,5),nominal(:)-q(:,2),-q(:,3)];
end
