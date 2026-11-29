function R = Euler2Rotation(phi, theta, psi)
    % rotation is body to inertial frame
    cp = cos(phi);   
    sp = sin(phi);
    ct = cos(theta); 
    st = sin(theta);
    cs = cos(psi);   
    ss = sin(psi);

    % Body to Inertial rotation matrix
    R = [ (ct*cs), (sp*st*cs - cp*ss), (cp*st*cs + sp*ss);
          (ct*ss), (sp*st*ss + cp*cs), (cp*st*ss - sp*cs);
          (-st),   (sp*ct),            (cp*ct)]; 
end