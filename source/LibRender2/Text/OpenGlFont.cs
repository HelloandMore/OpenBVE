using System;
using System.Drawing;
using OpenBveApi.Math;
using OpenBveApi.Textures;

namespace LibRender2.Text
{
	/// <summary>Represents a font.</summary>
	public sealed class OpenGlFont : IDisposable
	{
		// --- members ---
		/// <summary>The underlying font.</summary>
		private readonly Font Font;
		/// <summary>The size of the underlying font in pixels.</summary>
		public readonly float FontSize;
		/// <summary>The 4352 tables containing 256 character each to make up 1114112 code points (U+0000...U+10FFFF).</summary>
		private readonly OpenGlFontTable[] Tables;

		private bool disposed;

		// --- constructors ---
		/// <summary>Creates a new font.</summary>
		/// <param name="family">The font family.</param>
		/// <param name="size">The size in pixels.</param>
		public OpenGlFont(FontFamily family, float size)
		{
			Font = new Font(family, size, FontStyle.Regular, GraphicsUnit.Pixel);
			FontSize = size;
			Tables = new OpenGlFontTable[4352];
		}

		// --- functions ---
		/// <summary>Gets data associated with the specified codepoint.</summary>
		/// <param name="text">The string containing the codepoint.</param>
		/// <param name="offset">The offset at which to read the codepoint. For surrogate pairs, two characters are read, and one otherwise.</param>
		/// <param name="texture">Receives the texture that contains the codepoint.</param>
		/// <param name="data">Receives the data that describes the codepoint.</param>
		/// <returns>The number of characters read.</returns>
		public int GetCharacterData(string text, int offset, out Texture texture, out OpenGlFontChar data)
		{
			int value = char.ConvertToUtf32(text, offset);
			int hi = value >> 8;
			int lo = value & 0xFF;

			if (Tables[hi] == null || Tables[hi].Texture == null)
			{
				lock (BaseRenderer.GdiPlusLock)
				{
					try
					{
						// On 32-bit, try to free memory before creating font tables
						if (IntPtr.Size == 4)
						{
							long totalMemory = GC.GetTotalMemory(false);
							if (totalMemory > 1400 * 1024 * 1024) // 1.4GB threshold
							{
								GC.Collect(2, GCCollectionMode.Forced, true, true);
								GC.WaitForPendingFinalizers();
								GC.Collect(2, GCCollectionMode.Forced, true, true);
							}
						}

						Tables[hi] = new OpenGlFontTable(Font, hi << 8);
					}
					catch (OutOfMemoryException)
					{
						// If we can't create font table, return a fallback
						// Create a minimal 1x1 texture as fallback
						byte[] fallbackBytes = new byte[4] { 255, 255, 255, 255 };
						texture = new Texture(1, 1, OpenBveApi.Textures.PixelFormat.RGBAlpha, fallbackBytes, null);
						data = new OpenGlFontChar(new Vector4(0, 0, 1, 1), new Vector2(8, 12), new Vector2(8, 12));
						return value >= 0x10000 ? 2 : 1;
					}
				}
			}

			texture = Tables[hi].Texture;
			data = Tables[hi].Characters[lo];
			return value >= 0x10000 ? 2 : 1;
		}

		/// <summary>Measures the size of a string as it would be rendered using this font.</summary>
		/// <param name="text">The string to render.</param>
		/// <returns>The size of the string.</returns>
		public Vector2 MeasureString(string text)
		{
			double width = 0;
			double height = 0;

			if (text != null)
			{
				for (int i = 0; i < text.Length; i++)
				{
					i += GetCharacterData(text, i, out Texture _, out OpenGlFontChar data) - 1;
					width += data.TypographicSize.X;

					if (data.TypographicSize.Y > height)
					{
						height = data.TypographicSize.Y;
					}
				}
			}

			return new Vector2(width, height);
		}

		private void Dispose(bool disposing)
		{
			if (!disposed)
			{
				if (disposing)
				{
					Font?.Dispose();
				}

				disposed = true;
			}
		}

		public void Dispose()
		{
			Dispose(true);
			GC.SuppressFinalize(this);
		}

		~OpenGlFont()
		{
			Dispose(true);
		}
	}
}
