//! Lexer for ClearNC v1.

use crate::diagnostics::SourceSpan;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TokenKind {
    Ident,
    Number,
    Str,
    LBrace,
    RBrace,
    LParen,
    RParen,
    LBracket,
    RBracket,
    Comma,
    Colon,
    Semi,
    Eq,
    Plus,
    Minus,
    Star,
    Slash,
    Percent,
    Gt,
    Lt,
    Gte,
    Lte,
    EqEq,
    Neq,
    DotDot,
    Eof,
}

#[derive(Debug, Clone)]
pub struct Token {
    pub kind: TokenKind,
    pub value: String,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct LexError {
    pub message: String,
    pub span: SourceSpan,
}

pub fn tokenize(source: &str) -> Result<Vec<Token>, LexError> {
    // Strip leading UTF-8 BOM(s) (\u{FEFF}) so BOM-prefixed files lex cleanly at Line 1, Col 1.
    let source = source.trim_start_matches('\u{FEFF}');
    let chars: Vec<char> = source.chars().collect();
    let n = chars.len();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;
    let mut tokens = Vec::new();

    while i < n {
        let ch = chars[i];
        if ch == ' ' || ch == '\t' || ch == '\r' {
            i += 1;
            col += 1;
            continue;
        }
        if ch == '\n' {
            i += 1;
            line += 1;
            col = 1;
            continue;
        }
        // Line comment //
        if ch == '/' && i + 1 < n && chars[i + 1] == '/' {
            while i < n && chars[i] != '\n' {
                i += 1;
                col += 1;
            }
            continue;
        }
        // Block comment /* ... */
        if ch == '/' && i + 1 < n && chars[i + 1] == '*' {
            let start = SourceSpan::new(line, col);
            i += 2;
            col += 2;
            let mut closed = false;
            while i + 1 < n {
                if chars[i] == '*' && chars[i + 1] == '/' {
                    i += 2;
                    col += 2;
                    closed = true;
                    break;
                }
                if chars[i] == '\n' {
                    line += 1;
                    col = 1;
                } else {
                    col += 1;
                }
                i += 1;
            }
            if !closed {
                return Err(LexError {
                    message: "Unterminated block comment".into(),
                    span: start,
                });
            }
            continue;
        }

        let span = SourceSpan::new(line, col);

        // String literal
        if ch == '"' {
            i += 1;
            col += 1;
            let mut buf = String::new();
            let mut closed = false;
            while i < n {
                let c = chars[i];
                if c == '"' {
                    i += 1;
                    col += 1;
                    closed = true;
                    break;
                }
                if c == '\\' && i + 1 < n {
                    let nxt = chars[i + 1];
                    buf.push(match nxt {
                        'n' => '\n',
                        't' => '\t',
                        '"' => '"',
                        '\\' => '\\',
                        other => other,
                    });
                    i += 2;
                    col += 2;
                } else if c == '\n' {
                    return Err(LexError {
                        message: "Unterminated string literal".into(),
                        span,
                    });
                } else {
                    buf.push(c);
                    i += 1;
                    col += 1;
                }
            }
            if !closed {
                return Err(LexError {
                    message: "Unterminated string literal".into(),
                    span,
                });
            }
            tokens.push(Token {
                kind: TokenKind::Str,
                value: buf,
                span,
            });
            continue;
        }

        // Number
        if ch.is_ascii_digit() {
            let start = i;
            while i < n && chars[i].is_ascii_digit() {
                i += 1;
                col += 1;
            }
            if i < n && chars[i] == '.' && (i + 1 >= n || chars[i + 1] != '.') {
                i += 1;
                col += 1;
                while i < n && chars[i].is_ascii_digit() {
                    i += 1;
                    col += 1;
                }
            }
            let text: String = chars[start..i].iter().collect();
            tokens.push(Token {
                kind: TokenKind::Number,
                value: text,
                span,
            });
            continue;
        }

        // Identifier
        if ch.is_ascii_alphabetic() || ch == '_' {
            let start = i;
            while i < n && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                i += 1;
                col += 1;
            }
            let text: String = chars[start..i].iter().collect();
            tokens.push(Token {
                kind: TokenKind::Ident,
                value: text,
                span,
            });
            continue;
        }

        // Two-char operators
        if i + 1 < n {
            let two: String = [chars[i], chars[i + 1]].iter().collect();
            let tk = match two.as_str() {
                ".." => Some(TokenKind::DotDot),
                ">=" => Some(TokenKind::Gte),
                "<=" => Some(TokenKind::Lte),
                "==" => Some(TokenKind::EqEq),
                "!=" => Some(TokenKind::Neq),
                _ => None,
            };
            if let Some(kind) = tk {
                i += 2;
                col += 2;
                tokens.push(Token { kind, value: two, span });
                continue;
            }
        }

        // Single-char tokens
        let single = match ch {
            '{' => Some(TokenKind::LBrace),
            '}' => Some(TokenKind::RBrace),
            '(' => Some(TokenKind::LParen),
            ')' => Some(TokenKind::RParen),
            '[' => Some(TokenKind::LBracket),
            ']' => Some(TokenKind::RBracket),
            ',' => Some(TokenKind::Comma),
            ':' => Some(TokenKind::Colon),
            ';' => Some(TokenKind::Semi),
            '=' => Some(TokenKind::Eq),
            '+' => Some(TokenKind::Plus),
            '-' => Some(TokenKind::Minus),
            '*' => Some(TokenKind::Star),
            '/' => Some(TokenKind::Slash),
            '%' => Some(TokenKind::Percent),
            '>' => Some(TokenKind::Gt),
            '<' => Some(TokenKind::Lt),
            _ => None,
        };
        if let Some(kind) = single {
            i += 1;
            col += 1;
            tokens.push(Token {
                kind,
                value: ch.to_string(),
                span,
            });
            continue;
        }

        return Err(LexError {
            message: format!("Unexpected character '{ch}'"),
            span,
        });
    }

    tokens.push(Token {
        kind: TokenKind::Eof,
        value: String::new(),
        span: SourceSpan::new(line, col),
    });
    Ok(tokens)
}
