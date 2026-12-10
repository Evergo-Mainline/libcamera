/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Linaro
 *
 * identity.vert - Identity vertex shader for pixel format conversion
 */

attribute vec4 vertexIn;
attribute vec2 textureIn;
varying vec2 textureOut;

uniform mat4 proj_matrix;
uniform float stride_factor;

/** Rotation to apply to the output: 0 for none, 1 for Rot270. */
uniform float rotate;

void main(void)
{
	/*
	 * Same scheme as bayer_unpacked.vert: rotate the vertex and leave
	 * textureIn untouched so the Bayer phase derived from it stays valid.
	 */
	vec4 position = vertexIn;
	if (rotate > 0.5)
		position = vec4(vertexIn.y, -vertexIn.x, vertexIn.z, vertexIn.w);

	gl_Position = proj_matrix * position;
	textureOut = vec2(textureIn.x * stride_factor, textureIn.y);
}
