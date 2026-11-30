function obj_descriptor = obj_inspect(image,descriptorFilename)
%{ 
ELG 5163 Machine Vision Challenge, 2026
Develop your "black box" solution below to process a preloaded input image and generate a text-based scene contents descriptor

note: this function script must not load any image but only use the image passed as 1st argument to the function call

inputs:
    - image: raw RGB input image preloaded into "image" array before running this script
	- descriptorFilename: output filename in the format ‘im01.dat’

output:
    - obj_descriptor: an array with n+1 rows and 4 columns [(n+1)x4] containing the scene descriptor 
	  where n is the number of detected objects
	  [n,          0,      0,      0
	   obj1_label, obj1_X, obj1_Y, obj1_angle
	   obj2_label, obj2_X, obj2_Y, obj2_angle
	   ... 
  	   objn_label, objn_X, objn_Y, objn_angle]
	   
	   Example with 5 objects (categories: I, L, Q, S, T) in sample image "im01.png"

	   	obj_descriptor = {5,0,0,0; 'I',-20,-10,0; 'L',-10,10,0; 'Q',-5,-10,0; 'S',10,10,0; 'T',10,-10,0};

		Output "im01.dat" file content
		5,0,0,0
		I,-20,-10,0
		L,-10,10,0
		Q,-5,-10,0
		S,10,10,0
		T,10,-10,0
%}


% *** BEGINNING OF YOUR BLACK BOX SOLUTION ***





% *** END OF YOUR BLACK BOX SOLUTION ***


% Export obj_descriptor to ".dat" text descriptor file (make sure to set current path on Matlab where file will be saved).
writecell(obj_descriptor,descriptorFilename); % Write the object descriptor into output filename (e.g., 'im01.dat')
end