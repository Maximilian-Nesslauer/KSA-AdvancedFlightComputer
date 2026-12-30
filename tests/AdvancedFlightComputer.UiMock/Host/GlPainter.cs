using System.Numerics;
using ImGuiNET;
using Silk.NET.OpenGL;

namespace AdvancedFlightComputer.UiMock;

/// <summary>Draws the triangles of ImGui with OpenGL 3.3.</summary>
internal sealed unsafe class GlPainter
{
    private const string VertexSource = """
        #version 330 core
        layout(location = 0) in vec2 pos;
        layout(location = 1) in vec2 uv;
        layout(location = 2) in vec4 color;
        uniform vec2 size;
        out vec2 at;
        out vec4 ink;
        void main() { at = uv; ink = color; gl_Position = vec4(2.0 * pos.x / size.x - 1.0, 1.0 - 2.0 * pos.y / size.y, 0.0, 1.0); }
        """;
    private const string FragmentSource = """
        #version 330 core
        in vec2 at;
        in vec4 ink;
        uniform sampler2D font;
        out vec4 result;
        void main() { result = vec4(ink.rgb, ink.a * texture(font, at).r); }
        """;

    private readonly GL _gl;
    private readonly uint _program, _array, _vertices, _indices;
    private readonly int _size;

    public GlPainter(GL gl)
    {
        _gl = gl;
        _program = gl.CreateProgram();
        uint vertex = Compile(ShaderType.VertexShader, VertexSource), fragment = Compile(ShaderType.FragmentShader, FragmentSource);
        gl.AttachShader(_program, vertex);
        gl.AttachShader(_program, fragment);
        gl.LinkProgram(_program);
        if (gl.GetProgram(_program, ProgramPropertyARB.LinkStatus) == 0)
            throw new InvalidOperationException(gl.GetProgramInfoLog(_program));
        gl.DeleteShader(vertex);
        gl.DeleteShader(fragment);
        _size = gl.GetUniformLocation(_program, "size");

        _array = gl.GenVertexArray();
        _vertices = gl.GenBuffer();
        _indices = gl.GenBuffer();
        gl.BindVertexArray(_array);
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, _vertices);
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, _indices);
        uint stride = (uint)sizeof(ImDrawVert);
        for (uint i = 0; i < 3; i++)
            gl.EnableVertexAttribArray(i);
        gl.VertexAttribPointer(0, 2, VertexAttribPointerType.Float, false, stride, (void*)0);
        gl.VertexAttribPointer(1, 2, VertexAttribPointerType.Float, false, stride, (void*)8);
        gl.VertexAttribPointer(2, 4, VertexAttribPointerType.UnsignedByte, true, stride, (void*)16);

        ImGui.GetIO().Fonts.GetTexDataAsAlpha8(out byte* pixels, out int width, out int height);
        uint font = gl.GenTexture();
        gl.BindTexture(TextureTarget.Texture2D, font);
        gl.PixelStore(PixelStoreParameter.UnpackAlignment, 1);
        gl.TexImage2D(TextureTarget.Texture2D, 0, InternalFormat.R8, (uint)width, (uint)height, 0, PixelFormat.Red, PixelType.UnsignedByte, pixels);
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, (int)GLEnum.Linear);
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, (int)GLEnum.Linear);
        ImGui.GetIO().Fonts.SetTexID((nint)font);
    }

    private uint Compile(ShaderType type, string source)
    {
        uint shader = _gl.CreateShader(type);
        _gl.ShaderSource(shader, source);
        _gl.CompileShader(shader);
        if (_gl.GetShader(shader, ShaderParameterName.CompileStatus) == 0)
            throw new InvalidOperationException(_gl.GetShaderInfoLog(shader));
        return shader;
    }

    public void Draw(ImDrawDataPtr data, int width, int height)
    {
        _gl.Viewport(0, 0, (uint)width, (uint)height);
        _gl.Disable(EnableCap.ScissorTest);
        _gl.ClearColor(0.024f, 0.031f, 0.039f, 1f);
        _gl.Clear(ClearBufferMask.ColorBufferBit);
        _gl.Enable(EnableCap.ScissorTest);
        _gl.Enable(EnableCap.Blend);
        _gl.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha);
        _gl.UseProgram(_program);
        _gl.Uniform2(_size, new Vector2(width, height));
        _gl.BindVertexArray(_array);
        _gl.BindBuffer(BufferTargetARB.ArrayBuffer, _vertices);
        for (int n = 0; n < data.CmdListsCount; n++)
        {
            ImDrawListPtr list = data.CmdLists[n];
            _gl.BufferData(BufferTargetARB.ArrayBuffer, (nuint)(list.VtxBuffer.Size * sizeof(ImDrawVert)), (void*)list.VtxBuffer.Data, BufferUsageARB.StreamDraw);
            _gl.BufferData(BufferTargetARB.ElementArrayBuffer, (nuint)(list.IdxBuffer.Size * sizeof(ushort)), (void*)list.IdxBuffer.Data, BufferUsageARB.StreamDraw);
            for (int c = 0; c < list.CmdBuffer.Size; c++)
            {
                ImDrawCmdPtr cmd = list.CmdBuffer[c];
                Vector4 clip = cmd.ClipRect;
                if (clip.Z <= clip.X || clip.W <= clip.Y)
                    continue;
                _gl.Scissor((int)clip.X, (int)(height - clip.W), (uint)(clip.Z - clip.X), (uint)(clip.W - clip.Y));
                _gl.BindTexture(TextureTarget.Texture2D, (uint)cmd.TextureId);
                _gl.DrawElementsBaseVertex(PrimitiveType.Triangles, cmd.ElemCount, DrawElementsType.UnsignedShort, (void*)(cmd.IdxOffset * sizeof(ushort)), (int)cmd.VtxOffset);
            }
        }
    }
}
